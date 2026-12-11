// #include <fstream>
#include <ego_planner/planner_manager.h>
#include <ego_planner/segment_timing.h>
#include <thread>
#include "visualization_msgs/msg/marker.hpp" // zx-todo

namespace ego_planner
{

  EGOPlannerManager::EGOPlannerManager() {}

  EGOPlannerManager::~EGOPlannerManager() {}

  void EGOPlannerManager::initPlanModules(rclcpp::Node::SharedPtr &node, PlanningVisualization::Ptr vis)
  {
    node->declare_parameter("manager/max_vel", -1.0);
    node->declare_parameter("manager/max_acc", -1.0);
    node->declare_parameter("manager/feasibility_tolerance", 0.0);
    node->declare_parameter("manager/control_points_distance", -1.0);
    node->declare_parameter("manager/planning_horizon", 5.0);
    node->declare_parameter("manager/use_distinctive_trajs", false);
    node->declare_parameter("manager/drone_id", -1);

    node->get_parameter("manager/max_vel", pp_.max_vel_);
    node->get_parameter("manager/max_acc", pp_.max_acc_);
    node->get_parameter("manager/feasibility_tolerance", pp_.feasibility_tolerance_);
    node->get_parameter("manager/control_points_distance", pp_.ctrl_pt_dist);
    node->get_parameter("manager/planning_horizon", pp_.planning_horizen_);
    node->get_parameter("manager/use_distinctive_trajs", pp_.use_distinctive_trajs);
    node->get_parameter("manager/drone_id", pp_.drone_id);

    horizontal_norm_limits_=node->declare_parameter("manager/horizontal_norm_limits",false);
    local_time_allocation_=node->declare_parameter("manager/local_time_allocation",false);
    max_jerk_=node->declare_parameter("manager/max_jerk",0.);
    tracking_response_=node->declare_parameter("manager/tracking_response_s",0.);
    if(!std::isfinite(tracking_response_) || tracking_response_<0.)throw std::invalid_argument("Invalid tracking response horizon");
    if(!std::isfinite(max_jerk_) || max_jerk_<0.) throw std::invalid_argument("Invalid planner jerk limit");
    clock_ = node->get_clock();
    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->preferred_clearance=node->declare_parameter("clearance/preferred_margin",0.);
    grid_map_->clearance_weight=node->declare_parameter("clearance/optimization_weight",0.);
    grid_map_->guide_clearance_weight=node->declare_parameter("clearance/guide_weight",0.);
    for(double v:{grid_map_->preferred_clearance,grid_map_->clearance_weight,grid_map_->guide_clearance_weight})
      if(!std::isfinite(v) || v<0.) throw std::invalid_argument("Invalid soft clearance preference");
    // grid_map_->initMap(nh);
    // The runtime optionally attaches its point-cloud snapshot to this adapter.

    bspline_optimizer_.reset(new BsplineOptimizer);
    // bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setParam(node);
    bspline_optimizer_->setEnvironment(grid_map_);
    bspline_optimizer_->a_star_.reset(new AStar);
    bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
  }

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj, const rclcpp::Time &epoch, bool terminal_rest,
                                        const std::vector<Eigen::Vector3d> *guide)
  {
    static int count = 0;
    if(grid_map_->planningExpired()) return false;
    printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);

    const double velocity_limit=pp_.max_vel_*(1.+pp_.feasibility_tolerance_)+1e-4;
    const double acceleration_limit=pp_.max_acc_*(1.+pp_.feasibility_tolerance_)+1e-4;
    if (!start_pt.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
        (start_vel.array().abs()>velocity_limit).any() ||
        (start_acc.array().abs()>acceleration_limit).any() ||
        (horizontal_norm_limits_ && (start_vel.head<2>().norm()>velocity_limit ||
                                    start_acc.head<2>().norm()>acceleration_limit))) {
      RCLCPP_ERROR(rclcpp::get_logger("ego_retime"), "Initial PVA is outside the requested derivative limits; cannot preserve it by retiming");
      return false;
    }

    if ((start_pt - local_target_pt).norm() < 1e-4)
    {
      cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }
    if(guide && (guide->size()<2 || !guide->front().allFinite()))return false;

    if((grid_map_->map || grid_map_->fence) && (grid_map_->getInflateOccupancy(start_pt) ||
                         grid_map_->getInflateOccupancy(local_target_pt))) {
      RCLCPP_WARN(rclcpp::get_logger("ego_planner"),"Start or local target intersects inflated occupancy/map limits");
      return false;
    }
    terminal_rest_ = terminal_rest;
    bspline_optimizer_->setTerminalRest(terminal_rest);
    bspline_optimizer_->setLocalTargetPt(local_target_pt);

    rclcpp::Time t_start = clock_->now();
    rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

    /*** STEP 1: INIT
    根据起始点和目标点的距离计算首个时间步长ts,向量的模大于0.1则用1.5倍否则用5倍
    ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    bool &flag_first_call = first_plan_, &flag_force_polynomial = force_polynomial_;
    bool flag_regenerate = false;
    do
    {
      if(grid_map_->planningExpired()) return false;
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      // 这里如果正常进入if（通常为初次生成），则do部分只进行一次，即只清空一次点集；若进入else则有可能对异常情况重置flag_regenerate并再do一次
      if(guide && guide->size()>=2) {
        if((guide->front()-start_pt).norm()>1e-6 || (guide->back()-local_target_pt).norm()>1e-6)return false;
        std::vector<double> arc(guide->size(),0.);
        for(size_t i=1;i<guide->size();++i) {
          if(!(*guide)[i].allFinite())return false;
          arc[i]=arc[i-1]+((*guide)[i]-(*guide)[i-1]).norm();
        }
        if(arc.back()<1e-6)return false;
        const int count=std::max(6,int(std::ceil(arc.back()/pp_.ctrl_pt_dist)));
        for(int i=0;i<=count;++i) {
          const double s=arc.back()*i/count;
          const size_t k=std::min(guide->size()-1,std::max(size_t(1),size_t(std::lower_bound(arc.begin(),arc.end(),s)-arc.begin())));
          const double f=(s-arc[k-1])/std::max(1e-12,arc[k]-arc[k-1]);
          point_set.push_back((*guide)[k-1]+f*((*guide)[k]-(*guide)[k-1]));
        }
        ts=arc.back()/(count*pp_.max_vel_);
        start_end_derivatives={start_vel,local_target_vel,start_acc,Eigen::Vector3d::Zero()};
        flag_first_call=false;flag_force_polynomial=false;
      }
      else if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;
        // 用于存储生成的轨迹
        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        // 判断 速度的平方/加速度 是否大于dist，并决定如何计算时间
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        if(max_jerk_>0.) {
          // A short displacement does not imply a short maneuver when the
          // initial state is moving. The quintic's velocity/acceleration terms
          // contribute O(36*dv/T^2) and O(9*a/T) to jerk. Seed sufficient time
          // before fitting/refining, rather than repeatedly stretching a tiny
          // spatial guide that cannot represent a smooth stop/return.
          time=std::max({time,std::sqrt(36.*(start_vel-local_target_vel).norm()/max_jerk_),
                              9.*start_acc.norm()/max_jerk_});
        }

        if (!flag_randomPolyTraj)
        // false生成一段单一的多项式轨迹，true生成一个包含随机插入点的轨迹
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = std::clamp((epoch - local_data_.start_time_).seconds(), 0.0, local_data_.duration_);

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
            }
            else
            {
              RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "pseudo_arc_length is empty, return!");
              continous_failures_count_++;
              return false;
            }
          }
        }

        // A late replan can leave fewer than two usable arc-length samples.
        // Regenerate with the native polynomial initialiser instead of looping
        // forever while trying to densify a zero-length warm-start segment.
        if (segment_point.size() < 2 || pseudo_arc_length.back() < 1e-9)
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id + 1 < pseudo_arc_length.size()) && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        // Warm starts were sampled every ctrl_pt_dist metres but assigned the
        // initial polynomial's 1.5 * ctrl_pt_dist / max_vel interval. That
        // gives only 2/3 nominal resampling speed (less when densified), before
        // optimization and derivative/heading retiming. Allocate
        // time from the actual resampling distance, not the initializer's
        // conservative multiplier. Exact future PVA and all final feasibility,
        // collision, stopping-continuation and heading checks remain unchanged.
        ts = cps_dist / pp_.max_vel_;

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    // 将轨迹变为B样条轨迹
    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    UniformBspline::setStartState(ctrl_pts, ts, start_pt, start_vel, start_acc);
    if (terminal_rest_) ctrl_pts.rightCols(3).colwise() = local_target_pt;

    vector<std::pair<int, int>> segments;
    segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);
    if(grid_map_->planningExpired()) return false;
    // 计算时间差并更新时间
    auto now = clock_->now();
    t_init = now - t_start;
    t_start = now;

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;

    if (pp_.use_distinctive_trajs)
    {
      // cout << "enter" << endl;
      std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
      cout << "\033[1;33m"
           << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

      double final_cost, min_cost = 999999.0;
      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
        {

          cout << "traj " << trajs.size() - i << " success." << endl;

          flag_step_1_success = true;
          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            ctrl_pts = ctrl_pts_temp;
          }

          // visualization
          point_set.clear();
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
        else
        {
          cout << "traj " << trajs.size() - i << " failed." << endl;
        }
      }

      t_opt = clock_->now() - t_start;

      visualization_->displayMultiInitPathList(vis_trajs, 0.2);
    }
    else
    {
      flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
      t_opt = clock_->now() - t_start;
      // static int vis_id = 0;
      visualization_->displayInitPathList(point_set, 0.2, 0);
    }

    cout << "plan_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      continous_failures_count_++;
      return false;
    }

    t_start = clock_->now();

    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double heading_scale=1.;

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    // Note: Only adjust time in single drone mode. But we still allow drone_0 to adjust its time profile.
    if (pp_.drone_id <= 0)
    {

      // Refine changes the control points again. Its optimizer success flag
      // is not a certificate of the resulting speed/acceleration limits.
      bool feasible = false;
      double last_translation_ratio=1.,last_heading_ratio=1.;
      const double stationary_time_budget=256.*ts;
      for (int attempt = 0; attempt <= 8; ++attempt) {
        if(grid_map_->planningExpired()) return false;
        if (!pos.getControlPoint().allFinite()) break;
        pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
        if(horizontal_norm_limits_) pos.setHorizontalLimits(pp_.max_vel_,pp_.max_acc_);
        pos.setJerkLimit(max_jerk_);
        double ratio;
        const bool translation_feasible=pos.checkFeasibility(ratio, false);
        const double heading_ratio=curve_heading_ ? curve_heading_->timingRatio(pos) : 1.;
        last_translation_ratio=ratio;last_heading_ratio=heading_ratio;
        if(translation_feasible && heading_ratio<=1.+1e-5) { feasible = true; break; }
        ratio=std::max(ratio,heading_ratio);
        RCLCPP_DEBUG(rclcpp::get_logger("ego_retime"), "retime attempt=%d ratio=%.5f dt=%.5f points=%ld", attempt, ratio, ts, pos.getControlPoint().cols());
        if (attempt == 8 || !std::isfinite(ratio)) break;
        // At rest, uniform knot scaling preserves the exact geometric detour
        // and zero initial derivatives. Refitting that same curve can introduce
        // fresh small bends and keep heading demand above its limit forever.
        // Moving starts still need the native boundary-preserving refit below.
        if(start_vel.norm()<1e-12 && start_acc.norm()<1e-12) {
          const double scale=std::max(1.05,ratio);
          if(pos.getTimeSum()*scale>stationary_time_budget) break;
          ts*=scale;
          pos=UniformBspline(pos.getControlPoint(),3,ts);
          heading_scale*=scale;
          continue; // Recheck translation AND heading before accepting.
        }
        const double scale=std::max(1.05,ratio);
        if(heading_ratio>1.+1e-5) heading_scale*=scale;
        // Refine the OPTIMIZED curve's moving exit, not the straight guide's
        // original derivative. Reintroducing that stale boundary creates hooks
        // at obstacle detours. Only the initial PVA is fixed to execution.
        auto velocity=pos.getDerivative();auto acceleration=velocity.getDerivative();
        start_end_derivatives[1]=velocity.evaluateDeBoorT(pos.getTimeSum())/scale;
        start_end_derivatives[3]=acceleration.evaluateDeBoorT(pos.getTimeSum())/(scale*scale);
        Eigen::MatrixXd points;
        if (!refineTrajAlgo(pos, start_end_derivatives, std::max(1.05,ratio), ts, points)) break;
        pos = UniformBspline(points, 3, ts);
      }
      if (!feasible) {
        RCLCPP_WARN(rclcpp::get_logger("ego_retime"),
                     "Candidate rejected by bounded retiming (translation ratio=%.5g, heading ratio=%.5g); not committed",
                     last_translation_ratio,last_heading_ratio);
        continous_failures_count_++;
        return false;
      }
    }
    else
    {
      static bool print_once = true;
      if (print_once)
      {
        print_once = false;
        RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "IN SWARM MODE, REFINE DISABLED!");
      }
    }

    if(grid_map_->planningExpired()) return false;
    if (!grid_map_->curveClear(pos)) {
      RCLCPP_WARN(rclcpp::get_logger("ego_planner"), "Full trajectory intersects obstacle/local window; not committed");
      return false;
    }

    TimingResult timing{pos};
    if(local_time_allocation_)timing=allocateSegmentTime(pos,curve_heading_?&*curve_heading_:nullptr,
      *grid_map_,pp_.max_vel_,pp_.max_acc_,max_jerk_,pp_.feasibility_tolerance_,horizontal_norm_limits_,executionPreference(terminal_rest));
    pos=std::move(timing.curve);
    if(grid_map_->planningExpired())return false;
    t_refine = clock_->now() - t_start; // Includes optional local-time fitting/validation.

    // save planned results
    // The initial PVA and this epoch describe the SAME reference time.
    updateTrajInfo(pos, epoch);
    heading_time_scale_=heading_scale;
    local_timing_gain_=timing.gain;
    guided_seed_=guide!=nullptr;
    execution_cost_=executionCost(pos,*grid_map_,pp_.max_vel_,pp_.max_acc_,max_jerk_,executionPreference(terminal_rest));

    static double sum_time = 0;
    static int count_success = 0;

    sum_time += (t_init + t_opt + t_refine).seconds();

    count_success++;

    // cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;
    cout << "total time:\033[42m" << (t_init + t_opt + t_refine).seconds() << "\033[0m,optimize:" << (t_init + t_opt).seconds() << ",refine:" << t_refine.seconds() << ",avg_time=" << sum_time / count_success << endl;

    // success. YoY
    continous_failures_count_ = 0;
    return true;
  }

  bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), clock_->now());

    return true;
  }

  bool EGOPlannerManager::checkCollision(int drone_id)
  {
    // if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
    if (local_data_.start_time_.seconds() < 1e9)
      return false;

    // double my_traj_start_time = local_data_.start_time_.toSec();
    // double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();
    double my_traj_start_time = local_data_.start_time_.seconds();
    double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.seconds();

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3, other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->getSwarmClearance())
      {
        return true;
      }
    }

    return false;
  }

  bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    total_len += (start_pos - waypoints[0]).norm();
    for (size_t i = 0; i < waypoints.size() - 1; i++)
    {
      total_len += (waypoints[i + 1] - waypoints[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = clock_->now();

    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    /*挨个读取点并计算点距判断是否需要插点，随后计算插点并写入矩阵，最后根据插点数量生成全局轨迹
      最终返回值为是否规划成功的布尔值 */
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = clock_->now();

    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    if(grid_map_->planningExpired()) return false;
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    try {reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);}
    catch(const std::length_error &e) {
      RCLCPP_WARN(rclcpp::get_logger("ego_retime"),"%s; retry with native polynomial initialization",e.what());
      return false;
    }
    catch(const std::invalid_argument &e) {
      RCLCPP_WARN(rclcpp::get_logger("ego_retime"),"No feasible boundary-preserving refit: %s",e.what());
      return false;
    }

    traj = UniformBspline(ctrl_pts, 3, ts);
    if(grid_map_->planningExpired()) return false;

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void EGOPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  void EGOPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    double maximum_dt = dt;
    const double velocity_limit=pp_.max_vel_*(1.+pp_.feasibility_tolerance_)+1e-4;
    for (int axis=0;axis<3;++axis) {
      const double acceleration=std::abs(start_end_derivative[2](axis));
      if (acceleration>1e-12) {
        const double headroom=velocity_limit-std::abs(start_end_derivative[0](axis));
        if (headroom<=0.) throw std::invalid_argument("Initial velocity/acceleration leaves no feasible start interval");
        maximum_dt=std::min(maximum_dt,2.*headroom/acceleration);
      }
    }

    if(horizontal_norm_limits_) {
      Eigen::Vector2d v=start_end_derivative[0].head<2>(),a=start_end_derivative[2].head<2>();
      const double a2=a.squaredNorm(),headroom=velocity_limit*velocity_limit-v.squaredNorm();
      if(a2>1e-20) {
        if(headroom<=0.) throw std::invalid_argument("Horizontal initial PVA leaves no feasible interval");
        const double dot=std::abs(v.dot(a));
        maximum_dt=std::min(maximum_dt,2.*headroom/(std::sqrt(dot*dot+a2*headroom)+dot));
      }
    }

    const Eigen::Vector3d start_p = bspline.evaluateDeBoorT(0.0);
    const Eigen::Vector3d end_p = bspline.evaluateDeBoorT(bspline.getTimeSum());
    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    // Increasing uniform dt also increases the fixed-start derivative control
    // points v +/- a*dt/2. Preserve their time resolution: add spans when the
    // trajectory is lengthened instead of pushing that boundary out of limits.
    const double requested=std::ceil(duration/maximum_dt);
    // This is a real-time fitting budget, not a spatial motion/arrival gate.
    // The native dense QR is quadratic in memory and cubic in compute. A cusp
    // in heading demand must not allocate GB or starve the flight heartbeat.
    if(!std::isfinite(requested) || requested>256. || requested<1.) {
      RCLCPP_WARN(rclcpp::get_logger("ego_retime"),
        "Retime fit budget: requested=%.0f ratio=%.4g T=%.4g->%.4g dt_max=%.4g start_v=%.4g start_a=%.4g",
        requested,ratio,time_origin,duration,maximum_dt,start_end_derivative[0].norm(),start_end_derivative[2].norm());
      throw std::length_error("Retimed candidate exceeds the 256-span fitting budget");
    }
    seg_num = std::max(seg_num, static_cast<int>(requested));
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (int i = 0; i <= seg_num; ++i)
    {
      point_set.push_back(bspline.evaluateDeBoorT(i * dt));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
    UniformBspline::setStartState(ctrl_pts, dt, start_p, start_end_derivative[0], start_end_derivative[2]);
    if (terminal_rest_) ctrl_pts.rightCols(3).colwise() = end_p;
  }

} // namespace ego_planner
