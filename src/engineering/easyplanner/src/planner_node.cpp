// Planning only. This executable has NO MAVROS/PX4 publishers or mode/arm clients.
#include <ego_planner/planner_manager.h>
#include <ego_planner/local_target.h>
#include <ego_planner/map_input.h>
#include <ego_planner/workspace.h>
#include <ego_planner/motion_reference.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <ego_planner/msg/execution_state.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <ego_planner/msg/bspline.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ego_planner/action/navigate.hpp>
#include <ego_planner/srv/evaluate_goals.hpp>
#include <algorithm>
#include <deque>
#include <sstream>
#include <iomanip>

namespace ego_planner {
class PlannerRuntime {
  using Navigate=action::Navigate;
  using GoalHandle=rclcpp_action::ServerGoalHandle<Navigate>;
 public:
  explicit PlannerRuntime(const rclcpp::Node::SharedPtr &node) : node_(node) {
    frame_ = node_->declare_parameter("frame_id", "odom");
    const auto environment=node_->declare_parameter("environment", "free_space");
    if(environment!="free_space" && environment!="local_obstacles")
      throw std::invalid_argument("environment must be free_space or local_obstacles");
    height_ = node_->declare_parameter("goal_height", .2);
    workspace_.x_min = node_->declare_parameter("scene/x_min", 0.);
    workspace_.x_max = node_->declare_parameter("scene/x_max", 5.4);
    workspace_.y_min = node_->declare_parameter("scene/y_min", 0.);
    workspace_.y_max = node_->declare_parameter("scene/y_max", 5.4);
    workspace_.floor_z = node_->declare_parameter("scene/floor_z", -.26);
    workspace_.validate();
    field_=loadField(*node_);
    if(field_.enabled) fence_=std::make_shared<FieldFence>(field_);
    period_ = node_->declare_parameter("replan_period", 1.0);
    route_guidance_=node_->declare_parameter("manager/route_guidance",false);
    route_clearance_=node_->declare_parameter("clearance/route_preferred_margin",0.);
    if(!std::isfinite(route_clearance_) || route_clearance_<0.)
      throw std::invalid_argument("Invalid route clearance preference");
    no_replan_ = node_->declare_parameter("no_replan_distance", .5);
    timeout_ = node_->declare_parameter("odometry_timeout", .5);
    execution_ = node_->declare_parameter("execution_mode", false);
    handover_ = node_->declare_parameter("handover_lead_s", .10);
    if (!std::isfinite(handover_) || handover_ <= 0.) throw std::invalid_argument("Invalid activation lead time");
    const double rad=std::acos(-1.)/180.;
    yaw_rate_=node_->declare_parameter("yaw_rate_limit_deg_s",30.)*rad;
    yaw_acc_=node_->declare_parameter("yaw_acceleration_deg_s2",30.)*rad;
    heading_lookahead_=node_->declare_parameter("heading_lookahead_s",1.);
    turn_threshold_=node_->declare_parameter("turn_before_move_deg",30.)*rad;
    heading_tolerance_=node_->declare_parameter("heading_tolerance_deg",5.)*rad;
    departure_correction_=node_->declare_parameter("departure_correction_deg",heading_tolerance_/rad)*rad;
    angular_stop_=node_->declare_parameter("settled_yaw_rate_deg_s",5.)*rad;
    position_tolerance_=node_->declare_parameter("settled_position_m",.04);
    turn_position_xy_=node_->declare_parameter("turn_position_tolerance_xy_m",.08);
    turn_position_z_=node_->declare_parameter("turn_position_tolerance_z_m",.04);
    speed_tolerance_=node_->declare_parameter("settled_speed_m_s",.08);
    stable_s_=node_->declare_parameter("settled_s",1.);
    for(double value:{yaw_rate_,yaw_acc_,heading_lookahead_,turn_threshold_,heading_tolerance_,departure_correction_,angular_stop_,
                      position_tolerance_,turn_position_xy_,turn_position_z_,speed_tolerance_,stable_s_})
      if(!std::isfinite(value) || value<=0.) throw std::invalid_argument("Invalid behavior limit");
    if(turn_threshold_<=heading_tolerance_) throw std::invalid_argument("Turn threshold must exceed exit tolerance");
    if(departure_correction_<heading_tolerance_ || departure_correction_>=turn_threshold_)
      throw std::invalid_argument("Departure correction must be between heading tolerance and moving turn threshold");
    auto input_mode = node_->declare_parameter("input_mode", "localization_px4");
    auto odom_topic = node_->declare_parameter("odometry_topic", "planning/odometry");
    auto goal_topic = node_->declare_parameter("goal_topic", "/move_base_simple/goal");
    if (!std::isfinite(height_) || !std::isfinite(period_) || !std::isfinite(timeout_) ||
        !std::isfinite(no_replan_) || period_ <= 0 || timeout_ <= 0 || no_replan_ < 0)
      throw std::invalid_argument("Invalid planner timing/height configuration");
    vis_ = std::make_shared<PlanningVisualization>(node_);
    manager_.initPlanModules(node_, vis_);
    manager_.grid_map_->fence=fence_;
    if(environment=="local_obstacles") {
      map_input_=std::make_unique<MapInput>(node_,frame_,field_);
      manager_.grid_map_->map=map_input_->map;
      manager_.grid_map_->height_min=node_->declare_parameter("map/planning_height_min",.15);
      manager_.grid_map_->height_max=node_->declare_parameter("map/planning_height_max",.25);
      if(!std::isfinite(manager_.grid_map_->height_min) || !std::isfinite(manager_.grid_map_->height_max) ||
         manager_.grid_map_->height_min>height_ || manager_.grid_map_->height_max<height_)
        throw std::invalid_argument("Planning height band must include goal_height");
      if(node_->get_parameter("optimization/dist0").as_double()<=0.)
        throw std::invalid_argument("Local obstacles require positive optimization/dist0");
    }
    if(fence_ && node_->get_parameter("optimization/dist0").as_double()<=0.)
      throw std::invalid_argument("Field rebound requires positive optimization/dist0");
    manager_.deliverTrajToOptimizer();
    manager_.setDroneIdtoOpt();
    if(execution_) manager_.configureCurveHeading(yaw_rate_,yaw_acc_,heading_lookahead_);
    manager_.configureArrivalTolerance(position_tolerance_);
    const auto &p = manager_.pp_;
    if (p.drone_id != 0 || p.use_distinctive_trajs ||
        !std::isfinite(p.max_vel_) || !std::isfinite(p.max_acc_) ||
        !std::isfinite(p.ctrl_pt_dist) || !std::isfinite(p.planning_horizen_) ||
        !(p.max_vel_ > 0 && p.max_acc_ > 0 && p.ctrl_pt_dist > 0 && p.planning_horizen_ > 0))
      throw std::invalid_argument("Use drone_id=0 and positive single-drone limits; distinctive trajectories are disabled here");
    trajectory_pub_ = node_->create_publisher<msg::Bspline>("planning/bspline", 1);
    motion_pub_=node_->create_publisher<msg::MotionTrajectory>("planning/trajectory",10);
    feedback_pub_=node_->create_publisher<nav_msgs::msg::Odometry>("planning/execution_feedback",1);
    auto latched = rclcpp::QoS(1).transient_local();
    path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("planning/path", latched);
    actual_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("planning/actual_path", latched);
    diagnostics_pub_=node_->create_publisher<std_msgs::msg::String>("planning/diagnostics",1);
    state_pub_ = node_->create_publisher<std_msgs::msg::String>("planning/state", latched);
    execution_pub_ = node_->create_publisher<msg::ExecutionState>("planning/execution_state", 1);
    if (execution_) seed_sub_ = node_->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      "offboard/tracking_seed", latched, [this](trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr m) { seed(*m); });
    if(execution_) alignment_sub_=node_->create_subscription<geometry_msgs::msg::TransformStamped>(
      "offboard/frame_alignment",latched,[this](geometry_msgs::msg::TransformStamped::ConstSharedPtr m) {
        if(enabled_ && rclcpp::Time(m->header.stamp)<execution_epoch_) return;
        if(alignment_ && rclcpp::Time(alignment_->header.stamp)==rclcpp::Time(m->header.stamp)) {
          const auto &a=alignment_->transform;const auto &b=m->transform;
          if(a!=b || alignment_->header.frame_id!=m->header.frame_id || alignment_->child_frame_id!=m->child_frame_id) {
            fail("Fixed frame alignment changed within the execution epoch");return;
          }
        }
        alignment_=m;combineOdometry();
      });
    scene_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("planning/workspace", latched);
    body_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("planning/body_pose", 1);
    publishScene();
    if (input_mode == "localization_px4") {
      lio_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>("localization/pose",
        rclcpp::SensorDataQoS().keep_last(1), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          lio_ = m; displayActualPose(*m); combineOdometry();
        });
      odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("mavros/local_position/odom",
        rclcpp::SensorDataQoS().keep_last(1), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          px4_ = m; combineOdometry();
        });
    } else if (input_mode == "odometry") {
      odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(odom_topic,
        rclcpp::SensorDataQoS().keep_last(1), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { odometry(*m); });
    } else throw std::invalid_argument("input_mode must be localization_px4 or odometry");
    goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(goal_topic, 1,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { goal(*m); });
    navigation_=rclcpp_action::create_server<Navigate>(node_,"planning/navigate",
      [this](const rclcpp_action::GoalUUID &,std::shared_ptr<const Navigate::Goal> g) {
        const auto reason=taskAdmission(*g);
        if(!reason.empty()) {
          RCLCPP_WARN(node_->get_logger(),"Task goal rejected: %s",reason.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle> h) {
        if(h!=task_goal_) return rclcpp_action::CancelResponse::REJECT;
        cancel_requested_=true;return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> h) { acceptTask(h); });
    evaluate_=node_->create_service<srv::EvaluateGoals>("planning/evaluate_goals",
      [this](srv::EvaluateGoals::Request::SharedPtr q,srv::EvaluateGoals::Response::SharedPtr r) {
        evaluateGoals(*q,*r);
      });
    takeoff_check_=node_->create_service<std_srvs::srv::Trigger>("planning/check_takeoff",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr r) {
        r->message=takeoffReadiness();r->success=r->message.empty();
        if(r->success) r->message="Field, hover point and configured map are ready";
      });
    stop_ = node_->create_service<std_srvs::srv::Trigger>("planning/stop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr r) {
        active_ = pending_ = false; departure_.reset(); phase_ = "STOPPED";
        r->success = true;
        r->message = execution_ ? "Planning stopped; active execution treats this as source failure and requests Land" :
                                 "Preview planning stopped; no flight mode was changed";
      });
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); });
    RCLCPP_WARN(node_->get_logger(), "%s; execution_mode=%s; input=%s",
      map_input_ ? "LOCAL OBSTACLES: binary point-cloud map, no visibility policy" : "FREE-SPACE: no obstacle avoidance",
      execution_ ? "true (requires Offboard permission)" : "false (preview only)", input_mode.c_str());
    if(fence_) {
      auto lo=fence_->minimum(),hi=fence_->maximum();
      RCLCPP_WARN(node_->get_logger(),"Field in odom XY=[%.2f,%.2f] x [%.2f,%.2f]; reference XY=[%.3f,%.3f] x [%.3f,%.3f]. Initialize at the configured scene's start/heading with takeoff offset (%.2f,%.2f).",
        field_.odomMin().x(),field_.odomMax().x(),field_.odomMin().y(),field_.odomMax().y(),
        lo.x(),hi.x(),lo.y(),hi.y(),field_.takeoff_offset.x(),field_.takeoff_offset.y());
    }
  }

 private:
  friend class PlannerRuntimeRegression;
  friend class NavigationApiRegression;
  rclcpp_action::Server<Navigate>::SharedPtr navigation_;
  std::shared_ptr<GoalHandle> task_goal_;
  rclcpp::Service<srv::EvaluateGoals>::SharedPtr evaluate_;
  std::optional<double> terminal_yaw_;
  bool terminal_turn_{false},cancel_requested_{false},cancel_braking_{false};
  rclcpp::Time manual_goal_stamp_{0,0,RCL_ROS_TIME};
  rclcpp::Node::SharedPtr node_;
  EGOPlannerManager manager_;
  std::unique_ptr<MapInput> map_input_;
  std::deque<std::shared_ptr<MotionReference>> reference_history_;
  uint64_t checked_revision_{0};
  bool obstacle_stop_{false};
  PlanningVisualization::Ptr vis_;
  enum class SettlePurpose { Brake, Turn, Goal, FinalYaw };
  std::string frame_, phase_{"WAIT_ODOMETRY"};
  double height_, period_, no_replan_, timeout_;
  Workspace workspace_;
  FieldConfig field_;
  FieldFence::Ptr fence_;
  bool have_odom_{false}, valid_odom_{false}, active_{false}, pending_{false}, final_segment_{false};
  bool execution_{false}, enabled_{false};
  bool route_guidance_{false};
  double route_clearance_{0.};
  double handover_;
  rclcpp::Time execution_epoch_{0,0,RCL_ROS_TIME};
  std::chrono::steady_clock::time_point seed_received_;
  Eigen::Vector3d seed_p_;
  std::shared_ptr<MotionReference> execution_reference_;
  std::string behavior_{"HOLD"};
  YawTrajectory scheduled_yaw_{YawTrajectory::hold(0.)};
  double seed_yaw_{0.},odom_yaw_{0.},odom_yaw_rate_{0.};
  double yaw_rate_,yaw_acc_,heading_lookahead_,turn_threshold_,heading_tolerance_,departure_correction_,angular_stop_;
  double position_tolerance_,turn_position_xy_,turn_position_z_,speed_tolerance_,stable_s_,settled_since_{-1.};
  int64_t publication_id_{0};
  rclcpp::Time diagnostic_stamp_{0,0,RCL_ROS_TIME},retry_after_{0,0,RCL_ROS_TIME};
  unsigned rejected_replans_{0},rejected_goals_{0};
  std::string plan_detail_;
  struct PlanCandidate {EGOPlannerManager::PlanningState state;Eigen::Vector3d goal;bool final;};
  // TURN aligns to this departure route. Keep the route, not a map snapshot;
  // revalidate against CURRENT inputs before rebasing its activation to MOVE.
  std::optional<PlanCandidate> departure_;
  unsigned departure_reuses_{0},departure_invalidations_{0};
  std::string departure_invalidation_reason_;
  double brake_distance_{0.},brake_extent_{0.},brake_duration_{0.},brake_peak_v_{0.},brake_peak_a_{0.},brake_peak_j_{0.};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  Eigen::Vector3d lio_p_{Eigen::Vector3d::Zero()};
  geometry_msgs::msg::TransformStamped::ConstSharedPtr alignment_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
  rclcpp::Publisher<msg::MotionTrajectory>::SharedPtr motion_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr feedback_pub_;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  Eigen::Vector3d odom_p_, odom_v_, goal_, pending_goal_;
  rclcpp::Publisher<msg::Bspline>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr actual_path_pub_;
  std::deque<geometry_msgs::msg::PoseStamped> actual_history_;
  rclcpp::Time displayed_stamp_{0,0,RCL_ROS_TIME};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<msg::ExecutionState>::SharedPtr execution_pub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr seed_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr body_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr lio_sub_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr lio_;
  nav_msgs::msg::Odometry::ConstSharedPtr px4_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_,takeoff_check_;
  rclcpp::TimerBase::SharedPtr timer_;

  void seed(const trajectory_msgs::msg::MultiDOFJointTrajectory &m) {
    seed_received_=std::chrono::steady_clock::now();
    if (m.points.empty()) {
      finishTask(Navigate::Result::PERMISSION_LOST,"Offboard permission released; no automatic resume");
      clearTaskIntent();
      enabled_=active_=pending_=false; departure_.reset(); execution_reference_.reset(); reference_history_.clear(); phase_="STOPPED"; return;
    }
    const rclcpp::Time epoch(m.header.stamp);
    if (enabled_ && epoch==execution_epoch_) return;
    finishTask(Navigate::Result::PERMISSION_LOST,"Execution epoch changed");clearTaskIntent();
    if (m.header.frame_id!=frame_ || m.points.size()!=1 || m.points[0].transforms.size()!=1 || epoch.nanoseconds()<=0) {
      fail("Invalid execution seed"); return;
    }
    const auto &p=m.points[0].transforms[0].translation;
    seed_p_=Eigen::Vector3d(p.x,p.y,p.z);
    if (!seed_p_.allFinite()) { fail("Non-finite execution seed"); return; }
    if(fence_ && !fence_->contains(seed_p_)) {
      execution_epoch_=epoch;enabled_=true;fail("Hover seed is outside the body/error-inset field");return;
    }
    const auto &q=m.points[0].transforms[0].rotation;
    Eigen::Quaterniond orientation(q.w,q.x,q.y,q.z);
    if(!orientation.coeffs().allFinite() || std::abs(orientation.norm()-1.)>.05) {
      fail("Invalid seed orientation");return;
    }
    auto rotation=orientation.normalized().toRotationMatrix();seed_yaw_=std::atan2(rotation(1,0),rotation(0,0));
    scheduled_yaw_=YawTrajectory::hold(seed_yaw_);behavior_="HOLD";settled_since_=-1.;publication_id_=0;
    execution_epoch_=epoch; enabled_=true; active_=pending_=false;goal_=pending_goal_=seed_p_;
    execution_reference_.reset();reference_history_.clear();obstacle_stop_=false;checked_revision_=0;brake_distance_=brake_extent_=brake_duration_=brake_peak_v_=brake_peak_a_=brake_peak_j_=0.; phase_="READY";
    departure_.reset();departure_reuses_=departure_invalidations_=0;
    departure_invalidation_reason_.clear();
  }

  void publishScene() {
    Workspace display=workspace_;
    if(fence_ || map_input_) {
      const Eigen::Vector3d minimum=field_.odomMin(),maximum=field_.odomMax();
      display.x_min=minimum.x();display.x_max=maximum.x();
      display.y_min=minimum.y();display.y_max=maximum.y();display.floor_z=minimum.z();
    }
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker outline;
    // Static scene geometry is timeless, including during rosbag clock startup.
    outline.header.frame_id=frame_;
    outline.ns="workspace"; outline.id=0; outline.type=Marker::LINE_STRIP;
    outline.action=Marker::ADD; outline.pose.orientation.w=1.;
    outline.scale.x=.025; outline.color.r=.20; outline.color.g=.85;
    outline.color.b=.95; outline.color.a=1.;
    const double xs[]={display.x_min,display.x_max,display.x_max,display.x_min,display.x_min};
    const double ys[]={display.y_min,display.y_min,display.y_max,display.y_max,display.y_min};
    for(int i=0;i<5;++i) {
      geometry_msgs::msg::Point p;p.x=xs[i];p.y=ys[i];p.z=display.floor_z;
      outline.points.push_back(p);
    }
    markers.markers.push_back(outline);
    // Plain outlines only; also clear labels/grid retained by an open RViz.
    for(int id=1;id<=5;++id) {
      Marker old=outline;old.id=id;old.points.clear();old.action=Marker::DELETE;
      markers.markers.push_back(old);
    }
    if(fence_) {
      const auto lo=fence_->minimum(),hi=fence_->maximum();Marker inset=outline;
      inset.ns="reference_fence";inset.id=0;inset.points.clear();inset.scale.x=.018;
      inset.color.r=1.;inset.color.g=.85;inset.color.b=.25;
      for(int corner:{0,1,3,2,0}) {
        geometry_msgs::msg::Point p;p.x=(corner&1)?hi.x():lo.x();p.y=(corner&2)?hi.y():lo.y();
        p.z=display.floor_z;inset.points.push_back(p);
      }
      markers.markers.push_back(inset);
    }
    scene_pub_->publish(markers);
  }
  bool fresh() const {
    const double age = (node_->now() - odom_stamp_).seconds();
    return have_odom_ && valid_odom_ && age >= -.05 && age <= timeout_;
  }
  void displayActualPose(geometry_msgs::msg::PoseStamped body) {
    const rclcpp::Time stamp(body.header.stamp);
    const double age=(node_->now()-stamp).seconds();
    const auto &p=body.pose.position;const auto &q=body.pose.orientation;
    Eigen::Quaterniond orientation(q.w,q.x,q.y,q.z);
    if (body.header.frame_id!=frame_ || stamp.nanoseconds()<=0 || stamp<=displayed_stamp_ ||
        age<-.05 || age>timeout_ || !Eigen::Vector3d(p.x,p.y,p.z).allFinite() ||
        !orientation.coeffs().allFinite() || std::abs(orientation.norm()-1.)>.05) return;
    orientation.normalize();
    body.pose.orientation.x=orientation.x();body.pose.orientation.y=orientation.y();
    body.pose.orientation.z=orientation.z();body.pose.orientation.w=orientation.w();
    displayed_stamp_=stamp;
    body_pub_->publish(body);
    // Display history only: at most 10 Hz / 3000 points. Never use planned poses.
    if (!actual_history_.empty() &&
        (stamp-rclcpp::Time(actual_history_.back().header.stamp)).seconds()<.1) return;
    actual_history_.push_back(body);
    if (actual_history_.size()>3000) actual_history_.pop_front();
    nav_msgs::msg::Path actual;actual.header=body.header;
    actual.poses.assign(actual_history_.begin(),actual_history_.end());
    actual_path_pub_->publish(actual);
  }
  void combineOdometry() {
    if (!lio_ || !px4_) return;
    auto stamp = [this](const auto &m) {
      return rclcpp::Time(m.header.stamp, node_->get_clock()->get_clock_type());
    };
    const auto &lp=lio_->pose.position;const auto &lq=lio_->pose.orientation;
    Eigen::Quaterniond lio_rotation(lq.w,lq.x,lq.y,lq.z);
    lio_p_=Eigen::Vector3d(lp.x,lp.y,lp.z);
    if (lio_->header.frame_id != frame_ || px4_->header.frame_id != "px4_odom" ||
        px4_->child_frame_id != "base_link" || !lio_p_.allFinite() ||
        !lio_rotation.coeffs().allFinite() || std::abs(lio_rotation.norm()-1.)>.05) {
      valid_odom_ = false; return;
    }
    double age=(node_->now()-stamp(*lio_)).seconds();
    // Execution uses a complete EKF state, not a LIO-pose/EKF-twist pair.
    // A 10 Hz LIO observation can legitimately be >100 ms behind the latest
    // EKF message just before its next update. Check each source's own age;
    // retain the pair check only for the legacy mixed-state preview below.
    if (age<-.05 || age>timeout_ ||
        (!execution_ && std::abs((stamp(*lio_)-stamp(*px4_)).seconds())>.10)) {
      valid_odom_=false;return;
    }
    if(!execution_) {
      // Preview has no executor alignment: LIO position/attitude with a body-frame
      // velocity projection is a preview approximation, not EKF execution feedback.
      nav_msgs::msg::Odometry preview;
      preview.header=lio_->header;preview.child_frame_id="base_link";
      preview.pose.pose=lio_->pose;preview.twist=px4_->twist;odometry(preview);return;
    }
    if(!alignment_ || rclcpp::Time(alignment_->header.stamp)!=execution_epoch_) {
      valid_odom_=false;return;
    }
    const auto &transform=alignment_->transform;
    const auto &q=transform.rotation;
    Eigen::Quaterniond r(q.w,q.x,q.y,q.z);
    Eigen::Vector3d shift(transform.translation.x,transform.translation.y,transform.translation.z);
    if(alignment_->header.frame_id!="px4_odom" || alignment_->child_frame_id!=frame_ ||
       !r.coeffs().allFinite() || std::abs(r.norm()-1.)>.05 || !shift.allFinite() ||
       std::abs(q.x)>1e-6 || std::abs(q.y)>1e-6) {
      valid_odom_=false;fail("Invalid executor frame alignment");return;
    }
    r.normalize();
    nav_msgs::msg::Odometry feedback=*px4_;
    const auto &fp=px4_->pose.pose.position;const auto &fq=px4_->pose.pose.orientation;
    Eigen::Vector3d p=r.conjugate()*(Eigen::Vector3d(fp.x,fp.y,fp.z)-shift);
    Eigen::Quaterniond body=r.conjugate()*Eigen::Quaterniond(fq.w,fq.x,fq.y,fq.z);
    feedback.header.frame_id=frame_;
    feedback.pose.pose.position.x=p.x();feedback.pose.pose.position.y=p.y();feedback.pose.pose.position.z=p.z();
    feedback.pose.pose.orientation.x=body.x();feedback.pose.pose.orientation.y=body.y();
    feedback.pose.pose.orientation.z=body.z();feedback.pose.pose.orientation.w=body.w();
    // Pose covariance uses parent-frame axes; twist/covariance remain in base_link.
    using Covariance=Eigen::Matrix<double,6,6,Eigen::RowMajor>;
    Covariance axes=Covariance::Zero();
    axes.topLeftCorner<3,3>()=axes.bottomRightCorner<3,3>()=r.conjugate().toRotationMatrix();
    Eigen::Map<const Covariance> covariance(px4_->pose.covariance.data());
    Eigen::Map<Covariance>(feedback.pose.covariance.data())=axes*covariance*axes.transpose();
    // odometry() rotates velocity with THIS EKF attitude.
    odometry(feedback);
    if(valid_odom_) feedback_pub_->publish(feedback);
  }
  void odometry(const nav_msgs::msg::Odometry &m) {
    rclcpp::Time stamp(m.header.stamp, node_->get_clock()->get_clock_type());
    if (have_odom_ && stamp <= odom_stamp_) return;
    const auto &p = m.pose.pose.position;
    const auto &q = m.pose.pose.orientation;
    const auto &v = m.twist.twist.linear;
    Eigen::Vector3d position(p.x, p.y, p.z), velocity(v.x, v.y, v.z);
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    valid_odom_ = m.header.frame_id == frame_ && m.child_frame_id == "base_link" &&
      stamp.nanoseconds() > 0 && position.allFinite() && velocity.allFinite() &&
      rotation.coeffs().allFinite() && std::abs(rotation.norm() - 1.) <= .05 &&
      std::isfinite(m.twist.twist.angular.z);
    if (!valid_odom_) {
      RCLCPP_WARN(node_->get_logger(), "Reject odometry: require finite odom-frame body pose and base_link-frame twist");
      return;
    }
    odom_p_ = position;
    // nav_msgs/Odometry twist is expressed in child_frame_id (base_link).
    odom_v_ = rotation.normalized() * velocity;
    auto axes=rotation.normalized().toRotationMatrix();
    odom_yaw_=std::atan2(axes(1,0),axes(0,0));
    // Yaw rate of the ZYX heading (not body r when the vehicle is tilted).
    Eigen::Vector3d omega(m.twist.twist.angular.x,m.twist.twist.angular.y,m.twist.twist.angular.z);
    if(!omega.allFinite()) {valid_odom_=false;return;}
    Eigen::Vector3d world_omega=axes*omega;
    double horizontal=axes(0,0)*axes(0,0)+axes(1,0)*axes(1,0);
    if(horizontal<1e-6) {valid_odom_=false;return;}
    Eigen::Vector3d xdot=world_omega.cross(axes.col(0));
    odom_yaw_rate_=(axes(0,0)*xdot.y()-axes(1,0)*xdot.x())/horizontal;
    odom_stamp_ = stamp; have_odom_ = true;
    if(!lio_) lio_p_=position;
    geometry_msgs::msg::PoseStamped body;
    body.header = m.header; body.pose = m.pose.pose;
    if(!lio_) displayActualPose(body);
  }
  std::string goalAdmission(const geometry_msgs::msg::Point &p,const std::string &frame) const {
    if(execution_ && (!enabled_ || phase_=="ERROR" || phase_=="STOPPED")) return "Execution not enabled";
    if(!fresh() || frame!=frame_ || !std::isfinite(p.x) || !std::isfinite(p.y))
      return "Fresh odometry and a finite goal in the planning frame are required";
    if(!execution_ && (fence_ || map_input_) && manager_.grid_map_->getInflateOccupancy(odom_p_))
      return "Preview start is outside flight/query limits";
    const Eigen::Vector3d candidate(p.x,p.y,execution_ ? seed_p_.z() : height_);
    if((fence_ && !fence_->contains(candidate)) || (!fence_ && !workspace_.contains(p.x,p.y)))
      return "Goal outside body/error-inset field";
    if(map_input_) {
      if(!map_input_->fresh()) return "Local map is not fresh";
      auto map=map_input_->map;const auto &c=map->config();
      if((candidate.array()<c.minimum.array()).any() || (candidate.array()>c.maximum.array()).any() ||
         (map->contains(candidate) && map->blocked(candidate))) return "Goal outside storage or in inflated occupancy";
    }
    return "";
  }
  bool stopClear(const Eigen::Vector3d &p,double margin) const {
    if(!std::isfinite(margin) || margin<0.) return false;
    if(margin==0.) return true;
    if(fence_ && ((p-fence_->minimum()).head<2>().minCoeff()<margin-1e-9 ||
                  (fence_->maximum()-p).head<2>().minCoeff()<margin-1e-9)) return false;
    // A far task goal is checked again when it enters the live map. Never
    // expand route occupancy or apply the stop reserve to corridor passage.
    return !map_input_ || !map_input_->map->contains(p) ||
      map_input_->map->clearanceXY(p,margin).first>=margin-1e-9;
  }
  std::string taskAdmission(const Navigate::Goal &g) const {
    if(!execution_ || rclcpp::Time(g.execution_epoch)!=execution_epoch_) return "Execution epoch mismatch";
    if(rclcpp::Time(g.header.stamp)<manual_goal_stamp_) return "Task predates a valid manual goal";
    if(!std::isfinite(g.target.z) || std::abs(g.target.z-seed_p_.z())>1e-5 ||
       (g.use_yaw && !std::isfinite(g.yaw))) return "Task must keep hover height and use finite yaw";
    const auto reason=goalAdmission(g.target,g.header.frame_id);
    if(!reason.empty()) return reason;
    return stopClear({g.target.x,g.target.y,g.target.z},g.stop_clearance_m) ? "" : "Insufficient final-stop clearance";
  }
  void clearTaskIntent() {
    terminal_yaw_.reset();terminal_turn_=cancel_requested_=cancel_braking_=false;
  }
  void finishTask(uint8_t code,const std::string &detail) {
    if(!task_goal_) return;
    auto result=std::make_shared<Navigate::Result>();result->code=code;result->detail=detail;
    if(task_goal_->is_canceling() && code==Navigate::Result::CANCELED) task_goal_->canceled(result);
    else if(code==Navigate::Result::REACHED) task_goal_->succeed(result);
    else task_goal_->abort(result);
    task_goal_.reset();
  }
  void acceptTask(const std::shared_ptr<GoalHandle> &h) {
    // Recheck after acceptance: permission/inputs may have changed between callbacks.
    const auto &g=*h->get_goal();const auto reason=taskAdmission(g);
    if(!reason.empty()) {
      auto r=std::make_shared<Navigate::Result>();r->code=Navigate::Result::INPUT_LOST;r->detail=reason;
      h->abort(r);return;
    }
    finishTask(Navigate::Result::PREEMPTED,"Replaced by a new task goal");clearTaskIntent();
    task_goal_=h;if(g.use_yaw) terminal_yaw_=wrapYaw(g.yaw);
    queueGoal(Eigen::Vector3d(g.target.x,g.target.y,seed_p_.z()));
  }
  void queueGoal(const Eigen::Vector3d &candidate) {
    pending_goal_=candidate;pending_=true;obstacle_stop_=false;retry_after_=rclcpp::Time(0,0,RCL_ROS_TIME);
    vis_->displayGoalPoint(pending_goal_,Eigen::Vector4d(1.,.5,0.,1.),.10,0);
  }
  void goal(const geometry_msgs::msg::PoseStamped &m) {
    const auto reason=goalAdmission(m.pose.position,m.header.frame_id);
    if(!reason.empty()) {RCLCPP_WARN(node_->get_logger(),"Goal rejected: %s",reason.c_str());return;}
    const Eigen::Vector3d candidate(m.pose.position.x,m.pose.position.y,execution_ ? seed_p_.z() : height_);
    manual_goal_stamp_=node_->now();
    // A VALID manual goal owns the goal stream, even when its XY is unchanged.
    const bool had_task=bool(task_goal_);
    finishTask(Navigate::Result::PREEMPTED,"Manual RViz goal received");clearTaskIntent();
    if(!had_task && execution_ && (((pending_ || behavior_=="TURN" || behavior_=="BRAKE") &&
                      (candidate-pending_goal_).norm()<1e-4) ||
                     ((active_ || behavior_=="SETTLING" || phase_=="FINISHED") &&
                      (candidate-goal_).norm()<1e-4))) return;
    queueGoal(candidate);
  }
  void evaluateGoals(const srv::EvaluateGoals::Request &q,srv::EvaluateGoals::Response &r) {
    const size_t n=q.targets.size();
    if(n==0 || n>9 || q.terminal_yaws.size()!=n || !std::isfinite(q.stop_clearance_m) || q.stop_clearance_m<0.) {
      r.detail="Expected 1 to 9 matching candidates/yaws and a nonnegative stop clearance";return;
    }
    r.reachable.assign(n,false);r.path_length_m.assign(n,INFINITY);r.estimated_time_s.assign(n,INFINITY);
    r.evaluated.assign(n,false);
    r.endpoint_clearance_cost.assign(n,INFINITY);
    r.outside_local_window.assign(n,false);
    if(!execution_ || !enabled_ || phase_=="ERROR" || phase_=="STOPPED" ||
       rclcpp::Time(q.execution_epoch)!=execution_epoch_ || q.header.frame_id!=frame_ || !fresh() ||
       (map_input_ && !map_input_->fresh())) {
      r.detail="Invalid request, execution epoch or stale inputs";return;
    }
    // Copy only query settings. Never touch optimizer/departure/reference state.
    auto env=std::make_shared<PlanningEnvironment>(*manager_.grid_map_);
    env->planning_deadline=PlanningEnvironment::SteadyClock::now()+std::chrono::milliseconds(12);
    const auto epoch=node_->now()+rclcpp::Duration::from_seconds(handover_);
    const auto start=referenceAt(epoch).p;const auto heading=headingAt(epoch).position;
    // Keep native small height variations at the moving boundary valid, but
    // don't let this task query invent a climb/descent detour around a box.
    env->height_min=std::max(env->height_min,std::min(start.z(),seed_p_.z()));
    env->height_max=std::min(env->height_max,std::max(start.z(),seed_p_.z()));
    // Classify cheap admission/outside-window cases for EVERY candidate first.
    // One expensive detour cannot hide a later far-goal classification.
    for(size_t i=0;i<n;++i) {
      const auto &p=q.targets[i];const Eigen::Vector3d end(p.x,p.y,p.z);
      if(!end.allFinite() || !std::isfinite(q.terminal_yaws[i]) || std::abs(end.z()-seed_p_.z())>1e-5 ||
         !goalAdmission(p,q.header.frame_id).empty() || !stopClear(end,q.stop_clearance_m)) {r.evaluated[i]=true;continue;}
      // A blocked CURRENT start is an actual denial, never a far-goal
      // classification that task code could submit as progressive navigation.
      if(env->getInflateOccupancy(start)) {r.evaluated[i]=true;continue;}
      r.outside_local_window[i]=map_input_ && !map_input_->map->contains(end);
      if(env->getInflateOccupancy(end)) r.evaluated[i]=true;
    }
    for(size_t i=0;i<n;++i) {
      if(r.evaluated[i]) continue;
      if(env->planningExpired()) {r.detail="Local query budget exhausted; some candidates are unevaluated";break;}
      const auto &p=q.targets[i];const Eigen::Vector3d end(p.x,p.y,p.z);
      std::vector<Eigen::Vector3d> path{start,end};
      if(!env->segmentClear(start,end)) {
        AStar search;search.initGridMap(env,Eigen::Vector3i::Zero());
        if(!search.AstarSearch(env->getResolution(),start,end)) {
          if(env->planningExpired()) {r.detail="Local query budget exhausted; some candidates are unevaluated";break;}
          r.evaluated[i]=true;continue;
        }
        path=search.getPath();
      }
      double length=0.,first=heading,last=heading;bool first_edge=true;
      for(size_t j=1;j<path.size();++j) {
        auto d=path[j]-path[j-1];length+=d.norm();
        if(d.head<2>().norm()<1e-6) continue;
        last=std::atan2(d.y(),d.x());if(first_edge) {first=last;first_edge=false;}
      }
      auto turn_time=[this](double angle) {
        angle=std::abs(wrapYaw(angle));const double ramp=yaw_rate_*yaw_rate_/yaw_acc_;
        return angle<ramp ? 2.*std::sqrt(angle/yaw_acc_) : angle/yaw_rate_+yaw_rate_/yaw_acc_;
      };
      r.evaluated[i]=true;r.reachable[i]=true;r.path_length_m[i]=length;
      r.estimated_time_s[i]=length/manager_.pp_.max_vel_+turn_time(first-heading)+turn_time(q.terminal_yaws[i]-last);
      r.endpoint_clearance_cost[i]=env->clearanceCost(end);
    }
    r.ready=fresh() && (!map_input_ || map_input_->fresh());
    if(!r.ready) {std::fill(r.reachable.begin(),r.reachable.end(),false);r.detail="Inputs became stale during query";}
    else if(r.detail.empty()) r.detail="Local geometric estimate only; execution rechecks optimized curve and live inputs";
  }
  void taskFeedback() {
    if(!task_goal_) return;
    if(phase_=="ERROR" || phase_=="STOPPED") {
      finishTask(Navigate::Result::INPUT_LOST,"Planner "+phase_+": "+plan_detail_);clearTaskIntent();return;
    }
    if(phase_=="BLOCKED" && !cancel_requested_ && !cancel_braking_) {
      finishTask(Navigate::Result::BLOCKED,plan_detail_);clearTaskIntent();return;
    }
    auto feedback=std::make_shared<Navigate::Feedback>();feedback->phase=phase_;
    const auto &g=*task_goal_->get_goal();
    feedback->position_error_m=(lio_p_-Eigen::Vector3d(g.target.x,g.target.y,g.target.z)).norm();
    feedback->yaw_error_rad=g.use_yaw ? wrapYaw(g.yaw-odom_yaw_) : 0.;
    feedback->map_fresh=!map_input_ || map_input_->fresh();task_goal_->publish_feedback(feedback);
    if(phase_=="FINISHED") {finishTask(Navigate::Result::REACHED,"Actual position/yaw settled; holding");clearTaskIntent();}
  }
  void fail(const std::string &reason) {
    active_ = pending_ = false; departure_.reset(); phase_ = "ERROR";
    plan_detail_=reason;
    finishTask(Navigate::Result::INPUT_LOST,reason);clearTaskIntent();
    RCLCPP_ERROR(node_->get_logger(), "%s", reason.c_str());
  }
  void publishTrajectory() {
    auto &data = manager_.local_data_;
    msg::Bspline out;
    out.header.frame_id = frame_; out.header.stamp = node_->now();
    out.start_time = data.start_time_; out.order = 3; out.traj_id = ++publication_id_;
    if (execution_) out.execution_epoch = execution_epoch_;
    out.final_segment = final_segment_;
    auto knots = data.position_traj_.getKnot();
    out.knots.assign(knots.data(), knots.data() + knots.size());
    auto points = data.position_traj_.getControlPoint();
    for (int i = 0; i < points.cols(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = points(0,i); p.y = points(1,i); p.z = points(2,i);
      out.pos_pts.push_back(p);
    }
    emit(out,scheduled_yaw_,behavior_=="BRAKE" ? "BRAKE" : "MOVE");
    if(phase_=="ERROR") return;
    // Match Fast-Drone's native optimized control-polygon display, but only
    // for the final accepted reference, never a rejected optimizer candidate.
    vis_->displayOptimalList(points,0);
    nav_msgs::msg::Path path; path.header = out.header;
    const int count = std::max(2, static_cast<int>(std::ceil(data.duration_ / .05)));
    for (int i = 0; i <= count; ++i) {
      double t = data.duration_ * i / count;
      auto p = data.position_traj_.evaluateDeBoorT(t);
      geometry_msgs::msg::PoseStamped pose; pose.header = path.header;
      pose.header.stamp = data.start_time_ + rclcpp::Duration::from_seconds(t);
      pose.pose.position.x = p.x(); pose.pose.position.y = p.y(); pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1.; path.poses.push_back(pose);
    }
    path_pub_->publish(path);
  }
  void emit(const msg::Bspline &position,const YawTrajectory &yaw,const std::string &behavior) {
    ReferenceTrajectory candidate(position);
    if(!manager_.grid_map_->curveClear(candidate.positionCurve())) {
      fail("Reference intersects field/map limits or an inflated obstacle; not published");return;
    }
    if(execution_) {
      msg::MotionTrajectory motion;motion.position=position;motion.behavior=behavior;
      motion.yaw_times=yaw.times;motion.yaw_positions=yaw.positions;motion.yaw_rates=yaw.rates;
      auto next=std::make_shared<MotionReference>(motion,yaw_rate_,yaw_acc_);
      try {
        validateMotionHandover(*next,execution_reference_.get(),PVA{seed_p_},YawState{seed_yaw_,0.,0.});
      } catch(const std::invalid_argument &e) {
        fail(std::string("Invalid reference handover: ")+e.what());return;
      }
      // A safe replacement does not make the old NOW-to-activation motion
      // safe. Enforce this for MOVE, TURN and BRAKE at the single publication
      // boundary, including a successful obstacle replan and queued handovers.
      const auto clock=node_->now();
      if(!fresh() || (map_input_ && !map_input_->fresh())) {
        fail("Planning inputs became stale before reference submission");return;
      }
      if(!timelineClear(clock,next->epoch)) {
        fail("Reference before scheduled activation intersects field/map limits or an obstacle; requesting Land");return;
      }
      // Geometry checking also consumes time; reject late activation AFTER it.
      if(node_->now()>=next->epoch) {
        fail("Planning missed scheduled activation; no late reference published");return;
      }
      execution_reference_=next;
      reference_history_.push_back(execution_reference_);
      while(reference_history_.size()>1 && reference_history_[1]->epoch<=node_->now()) reference_history_.pop_front();
      motion_pub_->publish(motion);
    }
    trajectory_pub_->publish(position);
  }
  std::shared_ptr<MotionReference> referenceFor(const rclcpp::Time &time) const {
    for(auto i=reference_history_.rbegin();i!=reference_history_.rend();++i)
      if((*i)->epoch<=time) return *i;
    return {};
  }
  PVA referenceAt(const rclcpp::Time &time) {
    if(auto reference=referenceFor(time)) return reference->at(time);
    PVA ref;ref.p=seed_p_;return ref;
  }
  YawState headingAt(const rclcpp::Time &time) const {
    auto reference=referenceFor(time);
    return reference ? reference->heading(time) : YawState{seed_yaw_,0.,0.};
  }
  double goalHeading(const Eigen::Vector3d &p) const {
    auto d=pending_goal_-p;
    return d.head<2>().norm()>1e-4 ? std::atan2(d.y(),d.x()) : odom_yaw_;
  }
  void turn(const rclcpp::Time &epoch,double route_heading) {
    const auto state=referenceAt(epoch);const auto heading=headingAt(epoch);
    if(state.v.norm()>1e-6 || state.a.norm()>1e-6) throw std::runtime_error("Turn requested before reference stopped");
    if(manager_.grid_map_->getInflateOccupancy(state.p)) throw std::runtime_error("Turn hold point intersects an inflated obstacle or local map boundary");
    auto yaw=YawTrajectory::turn(heading,route_heading,yaw_rate_,yaw_acc_);
    msg::Bspline hold;hold.header.frame_id=frame_;hold.header.stamp=node_->now();
    hold.execution_epoch=execution_epoch_;hold.start_time=epoch;hold.traj_id=++publication_id_;
    hold.order=3;hold.final_segment=true;
    const double dt=std::max(.3,yaw.duration())/3.;
    for(int i=0;i<10;++i) hold.knots.push_back((i-3)*dt);
    geometry_msgs::msg::Point p;p.x=state.p.x();p.y=state.p.y();p.z=state.p.z();hold.pos_pts.assign(6,p);
    active_=pending_=false;behavior_="TURN";phase_="TURN";settled_since_=-1.;
    emit(hold,yaw,"TURN");
    // Replace the stale move path while turning: the planned position is stationary.
    nav_msgs::msg::Path path;path.header=hold.header;
    geometry_msgs::msg::PoseStamped pose;pose.header=path.header;pose.pose.position=p;pose.pose.orientation.w=1.;
    path.poses={pose};path_pub_->publish(path);
  }
  void stopForTurn(const rclcpp::Time &epoch) {
    departure_.reset();
    const auto start=referenceAt(epoch);
    // Braking is a boundary maneuver, not goal-position optimization.
    // Use the existing offboard stop profile and native EGO spline machinery.
    const double jerk=manager_.jerkLimit()>0. ? manager_.jerkLimit() : .6;
    auto &data=manager_.local_data_;
    data.position_traj_=smoothStop(start,manager_.pp_.max_vel_,manager_.pp_.max_acc_,jerk,
                                  manager_.pp_.feasibility_tolerance_,manager_.horizontalNormLimits());
    if(!manager_.grid_map_->curveClear(data.position_traj_))
      throw std::runtime_error("No collision-free smooth stop available; requesting Land");
    data.velocity_traj_=data.position_traj_.getDerivative();
    data.acceleration_traj_=data.velocity_traj_.getDerivative();
    data.start_time_=epoch;data.duration_=data.position_traj_.getTimeSum();data.start_pos_=start.p;
    scheduled_yaw_=YawTrajectory::stop(headingAt(epoch),yaw_rate_,yaw_acc_);
    final_segment_=true;active_=pending_=false;behavior_="BRAKE";phase_="BRAKE";settled_since_=-1.;
    // Record the actual accepted curve, not the endpoint estimate's duration.
    brake_duration_=data.duration_;
    brake_distance_=(data.position_traj_.evaluateDeBoorT(data.duration_)-start.p).head<2>().norm();
    auto points=data.position_traj_.getControlPoint();points.colwise()-=start.p;
    brake_extent_=points.topRows(2).colwise().norm().maxCoeff();
    brake_peak_v_=data.velocity_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff();
    brake_peak_a_=data.acceleration_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff();
    brake_peak_j_=data.acceleration_traj_.getDerivative().getControlPoint().colwise().norm().maxCoeff();
    publishTrajectory();
  }
  bool settled(const rclcpp::Time &clock,SettlePurpose purpose) {
    auto reference=referenceAt(clock);auto yaw=headingAt(clock);
    // Execution readiness belongs to PX4's feedback; task arrival belongs to
    // the planning observation. A LIO/EKF offset is diagnosed separately, not
    // imposed as two incompatible 4 cm circles during every intermediate stop.
    const double error=(purpose==SettlePurpose::Goal || purpose==SettlePurpose::FinalYaw) ?
      (lio_p_-goal_).norm() : (odom_p_-reference.p).norm();
    const Eigen::Vector3d hold_error=odom_p_-reference.p;
    // TURN is an intermediate maneuver, not exact task arrival. Permit a
    // bounded horizontal residual without relaxing height, BRAKE, or GOAL.
    const bool position_ready=purpose==SettlePurpose::Turn ?
      hold_error.head<2>().norm()<=turn_position_xy_ && std::abs(hold_error.z())<=turn_position_z_ :
      error<=position_tolerance_;
    bool ready=position_ready && odom_v_.norm()<=speed_tolerance_ &&
      std::abs(odom_yaw_rate_)<=angular_stop_ &&
      ((purpose!=SettlePurpose::Turn && purpose!=SettlePurpose::FinalYaw) ||
       std::abs(wrapYaw(odom_yaw_-yaw.position))<=heading_tolerance_);
    double now=clock.seconds();
    if(!ready) {settled_since_=-1.;return false;}
    if(settled_since_<0.) settled_since_=now;
    return now-settled_since_>=stable_s_;
  }
  void executionTick(const rclcpp::Time &epoch) {
    const auto clock=node_->now();
    if(phase_=="ERROR" || phase_=="STOPPED") return;
    if(cancel_requested_) {
      // Normal action cancellation keeps the reference alive. Stop through
      // the same full-curve collision check as an obstacle-triggered brake.
      cancel_requested_=false;cancel_braking_=true;terminal_turn_=false;terminal_yaw_.reset();
      checkedStop("Task canceled; checked braking to hold");return;
    }
    if(task_goal_ && behavior_!="BRAKE" && phase_!="BLOCKED") {
      const auto &g=*task_goal_->get_goal();
      if(!stopClear({g.target.x,g.target.y,g.target.z},g.stop_clearance_m)) {
        // New observations can shrink a previously admitted station. Stop
        // through the existing checked brake; report BLOCKED only when settled.
        terminal_turn_=false;terminal_yaw_.reset();
        checkedStop("Final observation station lost its stop clearance");return;
      }
    }
    if(pending_) {
      terminal_turn_=false;
      if(behavior_=="BRAKE") {
        pending_=false;
        const auto state=referenceAt(epoch);const auto yaw=headingAt(epoch);
        const bool stopped=state.v.norm()<1e-6 && state.a.norm()<1e-6;
        const double difference=std::abs(wrapYaw(goalHeading(state.p)-yaw.position));
        const double jerk=manager_.jerkLimit()>0. ? manager_.jerkLimit() : .6;
        // A later forward target can extend the motion before braking reaches
        // zero. Rejoin at future PVA, rather than forcing stop/start cycles for
        // a continuously updated short-lookahead goal stream.
        // Once the reference has stopped, keep the measured-stop/turn gate;
        // a late goal update must not bypass the remaining stability interval.
        if(!stopped && difference<=turn_threshold_ &&
           !needsStopBeforeGoal(state,pending_goal_,manager_.pp_.max_vel_,manager_.pp_.max_acc_,jerk,
                                manager_.pp_.feasibility_tolerance_,manager_.horizontalNormLimits())) {
          plan(epoch,true);return;
        }
        // A reverse/too-close target keeps the current stop, without starving completion.
      } else if(behavior_=="TURN") {
        plan(epoch,true);return;
      } else {
        auto state=referenceAt(epoch);auto yaw=headingAt(epoch);
        const double difference=std::abs(wrapYaw(goalHeading(state.p)-yaw.position));
        bool stopped=state.v.norm()<1e-6 && state.a.norm()<1e-6;
        if(stopped && (pending_goal_-state.p).norm()<1e-4) {plan(epoch,true);return;}
        const bool close_moving_goal=!stopped && needsStopBeforeGoal(state,pending_goal_,
          manager_.pp_.max_vel_,manager_.pp_.max_acc_,manager_.jerkLimit()>0. ? manager_.jerkLimit() : .6,
          manager_.pp_.feasibility_tolerance_,manager_.horizontalNormLimits());
        if(!stopped && (close_moving_goal || difference>turn_threshold_)) {stopForTurn(epoch);return;}
        plan(epoch,true);return;
      }
    }
    if(behavior_=="TURN" || behavior_=="BRAKE" || behavior_=="SETTLING") {
      if(execution_reference_ && (clock-execution_reference_->epoch).seconds()<execution_reference_->end_time) return;
      const auto purpose=terminal_turn_ ? SettlePurpose::FinalYaw : behavior_=="BRAKE" ? SettlePurpose::Brake :
                         behavior_=="TURN" ? SettlePurpose::Turn : SettlePurpose::Goal;
      if(!settled(clock,purpose)) return;
      if(cancel_braking_) {
        cancel_braking_=false;obstacle_stop_=false;behavior_="HOLD";phase_="FINISHED";
        goal_=pending_goal_=referenceAt(clock).p;
        finishTask(Navigate::Result::CANCELED,"Checked stop settled; holding without leaving Offboard");return;
      }
      if(terminal_turn_) {terminal_turn_=false;behavior_="HOLD";phase_="FINISHED";return;}
      if(behavior_=="BRAKE") {
        // A checked obstacle stop is not arrival at the requested goal. Keep
        // holding, but let an explicit retry of the SAME goal be accepted.
        if(obstacle_stop_) {behavior_="HOLD";phase_="BLOCKED";return;}
        plan(epoch,true);return;
      }
      if(behavior_=="TURN") {
        plan(epoch,true);return;
      }
      if(terminal_yaw_ && (std::abs(wrapYaw(*terminal_yaw_-headingAt(epoch).position))>1e-6 ||
                          std::abs(wrapYaw(*terminal_yaw_-odom_yaw_))>heading_tolerance_)) {
        turn(epoch,*terminal_yaw_);terminal_turn_=true;return;
      }
      behavior_="HOLD";phase_="FINISHED";return;
    }
    if(!active_) return;
    auto &data=manager_.local_data_;
    double elapsed=(clock-data.start_time_).seconds();
    if(elapsed>=execution_reference_->end_time) {
      if(!final_segment_) {fail("Non-final position segment expired");return;}
      active_=false;behavior_="SETTLING";phase_="SETTLING";settled_since_=-1.;return;
    }
    const double remaining=execution_reference_->duration-elapsed;
    const bool urgent=!final_segment_ && remaining<=period_+2.*handover_;
    if((elapsed>period_ || urgent) && (clock>=retry_after_ || urgent) &&
        (!final_segment_ || (referenceAt(clock).p-goal_).norm()>no_replan_)) {
      if(!plan(epoch,false,true)) planningRejected(false,plan_detail_);
    }
  }
  bool exitClear(UniformBspline curve,bool final_goal) {
    if(final_goal || (!fence_ && !map_input_)) return true;
    const double T=curve.getTimeSum();auto velocity=curve.getDerivative(),acceleration=velocity.getDerivative();
    const PVA exit{curve.evaluateDeBoorT(T),velocity.evaluateDeBoorT(T),acceleration.evaluateDeBoorT(T)};
    const auto stop=smoothStop(exit,manager_.pp_.max_vel_,manager_.pp_.max_acc_,
        manager_.jerkLimit()>0. ? manager_.jerkLimit() : .6,
        manager_.pp_.feasibility_tolerance_,manager_.horizontalNormLimits());
    return manager_.grid_map_->curveClear(stop);
  }
  bool exitClear(LocalTrajData &data,bool final_goal) {return exitClear(data.position_traj_,final_goal);}
  std::optional<PlanCandidate> buildCandidate(const rclcpp::Time &epoch,bool new_goal) {
    // The native manager works on scratch state for this entire attempt. No
    // failed goal/target/refine attempt can corrupt the committed global guide
    // or local curve. Publication belongs exclusively to plan() below.
    struct Restore {
      EGOPlannerManager &manager;EGOPlannerManager::PlanningState state;
      ~Restore() {manager.restorePlanningState(state);}
    } restore{manager_,manager_.planningState()};
    auto reject=[this](const std::string &reason)->std::optional<PlanCandidate> {plan_detail_=reason;return std::nullopt;};
    // Reserve 20% (at most 20 ms) of the existing handover lead for final checks,
    // message construction and transport. One steady-clock deadline is shared
    // by local-target A*, all optimization retries and native refinement.
    const auto started=PlanningEnvironment::SteadyClock::now();
    const double reserve=std::min(.02,.2*handover_);
    const double available=std::max(0.,(epoch-node_->now()).seconds()-reserve);
    ScopedPlanningDeadline budget(*manager_.grid_map_,execution_ ?
      started+std::chrono::duration_cast<PlanningEnvironment::SteadyClock::duration>(std::chrono::duration<double>(available)) :
      PlanningEnvironment::SteadyClock::time_point::max());
    Eigen::Vector3d p = odom_p_, v = odom_v_, a = Eigen::Vector3d::Zero();
    if (execution_) {
      PVA state;
      if (execution_reference_) state=execution_reference_->at(epoch);
      else state.p=seed_p_;
      p=state.p;v=state.v;a=state.a;
    } else if (active_) {
      auto &old = manager_.local_data_;
      const double t = std::clamp((epoch - old.start_time_).seconds(), 0., old.duration_);
      p = old.position_traj_.evaluateDeBoorT(t);
      v = old.velocity_traj_.evaluateDeBoorT(t);
      a = old.acceleration_traj_.evaluateDeBoorT(t);
    }
    const Eigen::Vector3d destination = new_goal ? pending_goal_ : goal_;
    if((p-destination).norm()<1e-4) return reject("Coincident planning destination");
    if (new_goal) {
      // Commit only after acceptance. An ignored near-coincident click must
      // not overwrite the active goal while leaving its old global guide alive.

      // This polynomial is a geometric guide, never the executed reference.
      // Native global timing (4 * distance / max_vel for a single segment) can
      // turn a low-speed moving boundary into a large overshoot/reversal. Keep
      // execution guidance on the start-goal segment; the LOCAL spline below
      // still starts from the exact future p/v/a, including during retargets.
      const Eigen::Vector3d guide_v=execution_ ? Eigen::Vector3d::Zero().eval() : v;
      const Eigen::Vector3d guide_a=execution_ ? Eigen::Vector3d::Zero().eval() : a;
      if (!manager_.planGlobalTraj(p, guide_v, guide_a, destination, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero())) {
        return reject("Global reference generation failed");
      }
    }
    const auto &limits = manager_.pp_;
    auto target = selectLocalTarget(manager_.global_data_, p, destination,
      limits.planning_horizen_, limits.max_vel_, limits.max_acc_);
    // Once an unchanged destination has a committed final segment, do not
    // retract it back to a shorter intermediate guide on an ordinary replan.
    // A blocked intermediate target previously extended to the final goal;
    // switching back to a nearer non-rest exit can introduce a reversal/cusp.
    if(!new_goal && final_segment_) target={destination,Eigen::Vector3d::Zero()};
    if(map_input_ && manager_.grid_map_->getInflateOccupancy(target.p)) {
      // The straight global guide may put an INTERMEDIATE target inside a box.
      // Keep searching forward on that same guide for a free exit in the local
      // window. A* still provides the detour; never clear occupancy for a goal.
      const Eigen::Vector3d base=target.p,delta=destination-base;const double distance=delta.norm();
      bool exit=false;
      for(double step=.05;step<=distance+.05;step+=.05) {
        const auto q=(base+delta*(std::min(step,distance)/std::max(distance,1e-9))).eval();
        const auto low=map_input_->map->queryMin(),high=map_input_->map->queryMax();
        if((q.head<2>().array()<(low.head<2>().array()+.1)).any() ||
           (q.head<2>().array()>(high.head<2>().array()-.1)).any()) break;
        if(!manager_.grid_map_->getInflateOccupancy(q)) {
          // Stop at a free exit with one resolution of forward clearance.
          // Do NOT keep walking to the window edge: that silently replaces a
          // local horizon with a much longer, poorly fitting detour.
          const auto ahead=(q+delta/std::max(distance,1e-9)*
            std::min(manager_.grid_map_->getResolution(),(destination-q).norm())).eval();
          if(manager_.grid_map_->segmentClear(q,ahead)) {target.p=ahead;exit=true;break;}
        }
      }
      if(exit && (target.p-destination).norm()<1e-3) target.v.setZero();
      if(!exit) {
        if(map_input_->map->contains(destination) && manager_.grid_map_->getInflateOccupancy(destination)) {
          return reject("Observed final goal intersects an obstacle");
        }
        // The compact window need not contain the straight guide's far-side
        // exit. Reuse bounded A* to choose a reachable off-guide local target;
        // do not enlarge the map or clear occupied cells to create that exit.
        AStar guide;guide.initGridMap(manager_.grid_map_,{100,100,100});
        if(!guide.AstarSearch(manager_.grid_map_->getResolution(),p,destination,limits.planning_horizen_)) {
          return reject("No reachable local target around the obstacle");
        }
        const auto path=guide.getPath();
        if(path.size()<2) return reject("No usable local guide");
        target=targetFromGuide(path,destination,limits.max_vel_,3.*limits.ctrl_pt_dist);
      }
    }
    const bool final_goal = (target.p - destination).norm() < 1e-3;
    bool success = manager_.reboundReplan(p, v, a, target.p, target.v, new_goal || !active_, false, epoch, final_goal);
    if (!success && active_ && !new_goal)
      success = manager_.reboundReplan(p, v, a, target.p, target.v, true, false, epoch, final_goal);
    // Keep the native warm-start solution as a valid incumbent. A bounded
    // path-guided alternative may remove an obsolete detour, but never erase
    // that incumbent on timeout/failure. Both use the SAME future PVA/target,
    // full heading/time validation and stopping-continuation admission.
    if(route_guidance_ && execution_) {
      // Widen route guidance/selection, not the moving-boundary optimizer's
      // force. A stronger rebound/refine push can turn a feasible moving start
      // into an infeasible heading bend. Both candidates retain the established
      // optimizer and complete PVA/heading checks; only their route preference
      // uses this snapshot sharing the SAME hard map/fence and deadline.
      auto route_environment=std::make_shared<PlanningEnvironment>(*manager_.grid_map_);
      route_environment->preferred_clearance=std::max(route_environment->preferred_clearance,route_clearance_);
      route_environment->quadratic_clearance=route_clearance_>0.;
      std::optional<EGOPlannerManager::PlanningState> best;
      double best_cost=std::numeric_limits<double>::infinity();
      auto consider=[&] {
        if(!exitClear(manager_.local_data_,final_goal))return;
        auto &data=manager_.local_data_;
        const double execution_cost=executionCost(data.position_traj_,*route_environment,
          limits.max_vel_,limits.max_acc_,manager_.jerkLimit(),manager_.executionPreference(final_goal));
        double cost=execution_cost+
          (destination-data.position_traj_.evaluateDeBoorT(data.duration_)).norm()/limits.max_vel_;
        if(v.norm()<1e-6 && a.norm()<1e-6) {
          const CurveHeading h(yaw_rate_,yaw_acc_,heading_lookahead_,limits.max_vel_);
          const auto yaw=headingAt(epoch);
          cost+=YawTrajectory::turn(yaw,h.entryHeading(data.position_traj_,yaw.position),yaw_rate_,yaw_acc_).duration();
        }
        // Hysteresis: numerical/map flicker does not justify a route change.
        if(!best || cost<best_cost*.97) {
          best=manager_.planningState();best->cost=execution_cost;best_cost=cost;
        }
      };
      if(success)consider();
      auto remaining=std::chrono::duration<double>(manager_.grid_map_->planning_deadline-
                       PlanningEnvironment::SteadyClock::now()).count();
      if(remaining>.025) {
        std::vector<Eigen::Vector3d> guide;
        {
          ScopedPlanningDeadline search_budget(*route_environment,PlanningEnvironment::SteadyClock::now()+
            std::chrono::duration_cast<PlanningEnvironment::SteadyClock::duration>(std::chrono::duration<double>(std::min(.008,.2*remaining))));
          guide=routeGuide(route_environment,p,target.p);
        }
        if(guide.size()>=2) {
          ScopedPlanningDeadline alternative_budget(*manager_.grid_map_,manager_.grid_map_->planning_deadline-
            std::chrono::milliseconds(5));
          if(manager_.reboundReplan(p,v,a,target.p,target.v,true,false,epoch,final_goal,&guide))consider();
        }
      }
      success=bool(best);
      if(best)manager_.restorePlanningState(*best);
    }
    if(!success) return reject(manager_.grid_map_->planningExpired() ? "Planning budget expired" : "No feasible local trajectory");
    if(!exitClear(manager_.local_data_,final_goal)) {
      return reject("Local exit has no collision-free stopping continuation inside the map/field");
    }
    if (manager_.grid_map_->planningExpired() || !fresh() || (map_input_ && !map_input_->fresh()) ||
        (node_->now() - epoch).seconds() >= manager_.local_data_.duration_) {
      return reject("Planning budget expired or input became stale");
    }
    if(execution_ && node_->now()>=epoch) {
      return reject("Planning missed scheduled activation");
    }
    return PlanCandidate{manager_.planningState(),destination,final_goal};
  }
  void displayGuide(const PlanCandidate &candidate) {
    vis_->displayGoalPoint(candidate.goal,Eigen::Vector4d(1.,.5,0.,1.),.10,0);
    std::vector<Eigen::Vector3d> guide;auto global=candidate.state.global;
    const int count=std::max(2,static_cast<int>(std::ceil((candidate.goal-global.getPosition(0.)).norm()/.05)));
    for(int i=0;i<=count;++i) guide.push_back(global.getPosition(global.global_duration_*i/count));
    vis_->displayGlobalPathList(guide,.035,0);
  }
  // A route rejection is a navigation result, not a broken reference stream.
  // All such failures use this same keep / checked-stop / fault policy.
  void planningRejected(bool new_goal,const std::string &reason) {
    // A completed TURN whose retained goal can no longer be planned is a
    // stopped departure, not another reason to optimize at 20 Hz forever.
    // A rejected DIFFERENT goal still keeps the original route/turn intent.
    const bool stopped_departure=execution_ && behavior_=="TURN" && execution_reference_ &&
      (pending_goal_-goal_).norm()<1e-4 &&
      (node_->now()-execution_reference_->epoch).seconds()>=execution_reference_->end_time &&
      settled(node_->now(),SettlePurpose::Turn);
    plan_detail_=reason;pending_=false;pending_goal_=goal_;
    vis_->displayGoalPoint(goal_,Eigen::Vector4d(1.,.5,0.,1.),.10,0);
    if(new_goal) ++rejected_goals_;else ++rejected_replans_;
    RCLCPP_WARN(node_->get_logger(),"%s rejected: %s",new_goal ? "Goal" : "Replan",reason.c_str());
    if(task_goal_ && new_goal) {
      // Do not report a rejected task while silently following an old goal.
      // Retain live references through a checked stop, then report BLOCKED.
      terminal_yaw_.reset();terminal_turn_=false;
      if(!fresh() || (map_input_ && !map_input_->fresh())) fail("Task inputs failed; requesting Land");
      else checkedStop(reason);
      return;
    }
    if(!execution_) {
      if(active_ && !manager_.grid_map_->curveClear(manager_.local_data_.position_traj_,
          std::max(0.,(node_->now()-manager_.local_data_.start_time_).seconds()))) active_=false;
      if(!active_) phase_="BLOCKED";
      return;
    }
    if(!fresh() || (map_input_ && !map_input_->fresh())) {fail("Planning inputs failed; requesting Land");return;}
    const auto now=node_->now();
    const bool safe=timelineClear(now) && (!execution_reference_ ||
      exitClear(execution_reference_->positionCurve(),execution_reference_->final));
    // A newly observed occupied FINAL goal is a geometric rejection, not an
    // optimizer timeout. Do not keep advancing toward it on an old clear leg.
    const bool final_goal_blocked=map_input_ && map_input_->map->contains(goal_) &&
      manager_.grid_map_->getInflateOccupancy(goal_);
    if(final_goal_blocked && behavior_=="MOVE") {checkedStop(reason);return;}
    const double remaining=execution_reference_ ? execution_reference_->duration-(now-execution_reference_->epoch).seconds() : 0.;
    if(safe && (!execution_reference_ || execution_reference_->final || remaining>period_+2.*handover_)) {
      if(behavior_=="BRAKE" && new_goal) obstacle_stop_=true;
      if(stopped_departure) {departure_.reset();behavior_="HOLD";phase_="BLOCKED";}
      else if(!execution_reference_ || (behavior_=="HOLD" && !active_)) phase_="BLOCKED";
      retry_after_=now+rclcpp::Duration::from_seconds(period_);return;
    }
    // A failed moving-boundary optimization is not proof that the destination
    // is blocked. If the committed route is still clear, preserve the goal and
    // retry once from the measured stationary state after a smooth stop. A
    // failed stationary retry falls through the existing BLOCKED policy below;
    // newly observed collisions still call checkedStop with explicit waiting.
    checkedStop(reason,!safe);
  }
  bool plan(const rclcpp::Time &epoch,bool new_goal,bool recovery=false) {
    const auto start=execution_ ? referenceAt(epoch) : PVA{odom_p_,odom_v_,Eigen::Vector3d::Zero()};
    const Eigen::Vector3d destination=new_goal ? pending_goal_ : goal_;
    if((start.p-destination).norm()<1e-4 && start.v.norm()<1e-6 && start.a.norm()<1e-6) {
      departure_.reset();
      pending_=active_=false;goal_=pending_goal_=destination;
      behavior_=execution_ ? "SETTLING" : "HOLD";phase_=execution_ ? "SETTLING" : "FINISHED";settled_since_=-1.;return true;
    }
    std::optional<PlanCandidate> candidate;
    bool reused_departure=false;
    if(execution_ && departure_ && (departure_->goal-destination).norm()<1e-4) {
      auto &data=departure_->state.local;
      const PVA boundary{data.position_traj_.evaluateDeBoorT(0.),data.velocity_traj_.evaluateDeBoorT(0.),
                         data.acceleration_traj_.evaluateDeBoorT(0.)};
      // A changed goal or reference boundary never borrows an old departure.
      // Map updates alone do not require reoptimization if this exact route
      // AND its stopping continuation are still clear in the latest map.
      // Preserve the original short-circuit order and decisions, but retain
      // WHICH check invalidated the route for the flight recording.
      std::string invalid;
      if(!(boundaryDifference(boundary,start)<=1e-5)) invalid="reference_boundary_changed";
      else if(!fresh()) invalid="feedback_stale";
      else if(map_input_ && !map_input_->fresh()) invalid="map_stale";
      else if(!manager_.grid_map_->curveClear(data.position_traj_)) invalid="route_not_clear";
      else if(!exitClear(data,departure_->final)) invalid="stopping_continuation_not_clear";
      if(invalid.empty()) {
        candidate=*departure_;
        const auto shift=epoch-data.start_time_;
        candidate->state.local.start_time_=epoch;
        candidate->state.global.global_start_time_=candidate->state.global.global_start_time_+shift;
        reused_departure=true;
      } else {
        departure_invalidation_reason_=std::move(invalid);
        departure_.reset();++departure_invalidations_;
      }
    }
    if(!candidate) candidate=buildCandidate(epoch,new_goal);
    if(!candidate) {if(!recovery) planningRejected(new_goal,plan_detail_);return false;}
    const auto heading=headingAt(epoch);
    const CurveHeading curve_heading(yaw_rate_,yaw_acc_,heading_lookahead_,manager_.pp_.max_vel_);
    if(execution_ && start.v.norm()<1e-6 && start.a.norm()<1e-6) {
      const double route_heading=curve_heading.entryHeading(candidate->state.local.position_traj_,heading.position);
      const bool turn_done=behavior_!="TURN" ||
        ((node_->now()-execution_reference_->epoch).seconds()>=execution_reference_->end_time && settled(node_->now(),SettlePurpose::Turn));
      // Only a completed, actually settled TURN may absorb a small route
      // correction while starting MOVE. Initial departures keep the original
      // tolerance. The existing yaw schedule joins the current angle/rate;
      // no angle jump, faster yaw or unchecked position curve is introduced.
      const double entry_tolerance=behavior_=="TURN" && turn_done ? departure_correction_ : heading_tolerance_;
      const bool aligned=std::abs(wrapYaw(route_heading-heading.position))<=entry_tolerance &&
        std::abs(wrapYaw(route_heading-odom_yaw_))<=entry_tolerance &&
        std::abs(odom_yaw_rate_)<=angular_stop_ && odom_v_.norm()<=speed_tolerance_;
      if(!aligned || !turn_done) {
        // Accept the destination/global guide together, but keep the current
        // position reference while aligning to THIS local obstacle-detour route.
        manager_.global_data_=candidate->state.global;goal_=pending_goal_=candidate->goal;pending_=false;
        departure_=*candidate;
        displayGuide(*candidate);plan_detail_.clear();
        if(behavior_=="TURN" && std::abs(wrapYaw(route_heading-execution_reference_->yaw.positions.back()))<=heading_tolerance_) return true;
        turn(epoch,route_heading);return phase_!="ERROR";
      }
    }
    YawTrajectory yaw=scheduled_yaw_;
    try {
      if(execution_) yaw=curve_heading.schedule(candidate->state.local.position_traj_,heading);
    } catch(const std::invalid_argument &e) {
      plan_detail_=std::string("No feasible heading schedule: ")+e.what();
      if(!recovery) planningRejected(new_goal,plan_detail_);return false;
    }
    if(execution_ && node_->now()>=epoch) {
      plan_detail_="Heading preparation missed activation";
      if(!recovery) planningRejected(new_goal,plan_detail_);return false;
    }
    // All potentially failing candidate work precedes this single commit.
    manager_.restorePlanningState(candidate->state);goal_=candidate->goal;
    if(reused_departure) ++departure_reuses_;
    departure_.reset();
    if(new_goal) pending_goal_=goal_;
    pending_=false;active_=true;phase_="ACTIVE";behavior_="MOVE";settled_since_=-1.;
    final_segment_=candidate->final;scheduled_yaw_=std::move(yaw);plan_detail_.clear();
    displayGuide(*candidate);publishTrajectory();return phase_!="ERROR";
  }
  // Checks exactly the chain the sampler will execute, including multiple
  // future handovers. The latest scheduled curve is not necessarily active yet.
  bool timelineClear(const rclcpp::Time &from,const std::optional<rclcpp::Time> &until=std::nullopt) {
    if(reference_history_.empty()) return !manager_.grid_map_->getInflateOccupancy(seed_p_);
    if(from<reference_history_.front()->epoch && manager_.grid_map_->getInflateOccupancy(seed_p_)) return false;
    for(size_t i=0;i<reference_history_.size();++i) {
      const auto &r=reference_history_[i];
      const auto begin=std::max(from,r->epoch);
      double end=std::numeric_limits<double>::infinity();
      if(i+1<reference_history_.size()) end=(reference_history_[i+1]->epoch-r->epoch).seconds();
      if(until) end=std::min(end,(*until-r->epoch).seconds());
      const double a=(begin-r->epoch).seconds();
      if(end<a) continue;
      if(!manager_.grid_map_->curveClear(r->positionCurve(),a,end)) return false;
    }
    return true;
  }
  void checkedStop(const std::string &reason,bool wait_for_new_goal=true) {
    const auto now=node_->now(),epoch=now+rclcpp::Duration::from_seconds(handover_);
    if(!timelineClear(now,epoch) || (execution_reference_ && !execution_reference_->final &&
         epoch>=execution_reference_->epoch+rclcpp::Duration::from_seconds(execution_reference_->duration))) {
      fail("No valid reference through braking activation; requesting Land");return;
    }
    obstacle_stop_=wait_for_new_goal;pending_=false;plan_detail_=reason;
    stopForTurn(epoch);
  }
  bool checkMapForTick(const rclcpp::Time &epoch) {
    try {return obstacleCheck(epoch);} catch(const std::exception &e) {fail(e.what());return false;}
  }
  bool obstacleCheck(const rclcpp::Time &epoch) {
    if(!map_input_) return true;
    if(execution_ && (phase_=="ERROR" || phase_=="STOPPED")) return false;
    auto map=map_input_->map;
    if(!map_input_->fresh()) {
      if(execution_ && enabled_) fail("Local point-cloud map stopped or became invalid; requesting Land");
      else if(active_) fail("Local point-cloud map stopped; preview cancelled");
      return false;
    }
    if(checked_revision_==map->revision()) return true;
    checked_revision_=map->revision();const auto clock=node_->now();
    if(execution_ && enabled_) {
      if(execution_reference_ && execution_reference_->epoch>clock && !timelineClear(clock,execution_reference_->epoch)) {
        fail("Collision before scheduled handover; requesting Land");return false;
      }
      if(!execution_reference_) {
        if(map->blocked(seed_p_)) {fail("Hover seed intersects an inflated obstacle/local map boundary");return false;}
        return true;
      }
      const bool route_clear=manager_.grid_map_->curveClear(execution_reference_->positionCurve(),
           std::max(0.,(clock-execution_reference_->epoch).seconds()));
      const bool exit_clear=exitClear(execution_reference_->positionCurve(),execution_reference_->final);
      if(behavior_=="MOVE" && map->contains(goal_) && manager_.grid_map_->getInflateOccupancy(goal_)) {
        checkedStop("Observed final goal intersects an obstacle; checked stop and wait for a new goal");
        return false;
      }
      if(route_clear && exit_clear) return true;
      // A new observed obstacle triggers an immediate EGO replan, not a wait
      // for the ordinary 1 s period. Keep the old PVA through activation.
      std::string detail=route_clear ? "Updated map invalidates stopping continuation" :
                                      "Updated map intersects remaining reference";
      if(active_ && behavior_=="MOVE") {
        if(plan(epoch,false,true)) return true;
        detail+="; replan: "+plan_detail_;
      }
      checkedStop(detail+"; checked stop and wait for a new goal");
      return false;
    }
    if(active_ && !manager_.grid_map_->curveClear(manager_.local_data_.position_traj_,
         std::max(0.,(clock-manager_.local_data_.start_time_).seconds()))) {
      if(!plan(epoch,false,true)) {planningRejected(false,plan_detail_);return false;}
      return true;
    }
    return true;
  }
  void diagnostics() {
    const auto clock=node_->now();
    if((clock-diagnostic_stamp_).seconds()<.2) return;
    diagnostic_stamp_=clock;
    std::ostringstream out;out<<std::setprecision(9)<<std::boolalpha;
    out<<"{\"phase\":\""<<phase_<<"\",\"behavior\":\""<<behavior_
       <<"\",\"input_fresh\":"<<fresh()<<",\"execution_enabled\":"<<enabled_;
    out<<",\"curve_heading_time_scale\":"<<manager_.headingTimeScale();
    out<<",\"local_timing_gain\":"<<manager_.localTimingGain();
    out<<",\"route_guided\":"<<manager_.guidedSeed()<<",\"route_execution_cost\":"<<manager_.executionCostValue();
    out<<",\"departure_staged\":"<<bool(departure_)
       <<",\"departure_reuses\":"<<departure_reuses_<<",\"departure_invalidations\":"<<departure_invalidations_;
    out<<",\"departure_invalidation_reason\":"<<std::quoted(departure_invalidation_reason_);
    out<<",\"rejected_replans\":"<<rejected_replans_<<",\"rejected_goals\":"<<rejected_goals_<<",\"plan_detail\":"<<std::quoted(plan_detail_);
    out<<",\"field_fence_enabled\":"<<bool(fence_);
    out<<",\"obstacle_map_enabled\":"<<bool(map_input_)
       <<",\"obstacle_map_fresh\":"<<(map_input_ && map_input_->fresh());
    if(execution_ && enabled_ && fresh()) {
      const auto ref=referenceAt(clock);const auto heading=headingAt(clock);
      out<<",\"hold_error_ekf_m\":"<<(odom_p_-ref.p).norm()
         <<",\"hold_error_ekf_xy_m\":"<<(odom_p_-ref.p).head<2>().norm()
         <<",\"hold_error_ekf_abs_z_m\":"<<std::abs(odom_p_.z()-ref.p.z())
         <<",\"goal_error_lio_m\":"<<(lio_p_-pending_goal_).norm()
         <<",\"lio_ekf_xy_m\":"<<(lio_p_-odom_p_).head<2>().norm()
         <<",\"speed_ekf_m_s\":"<<odom_v_.norm()
         <<",\"heading_error_ref_deg\":"<<wrapYaw(odom_yaw_-heading.position)*180./std::acos(-1.)
         <<",\"heading_error_goal_deg\":"<<wrapYaw(odom_yaw_-goalHeading(ref.p))*180./std::acos(-1.)
         <<",\"yaw_rate_ekf_deg_s\":"<<odom_yaw_rate_*180./std::acos(-1.)
         <<",\"stable_elapsed_s\":"<<(settled_since_<0. ? 0. : clock.seconds()-settled_since_)
         <<",\"brake_endpoint_offset_m\":"<<brake_distance_
         <<",\"brake_path_extent_m\":"<<brake_extent_
         <<",\"brake_reference_duration_s\":"<<brake_duration_
         <<",\"brake_peak_velocity_xy_m_s\":"<<brake_peak_v_
         <<",\"brake_peak_acceleration_xy_m_s2\":"<<brake_peak_a_
         <<",\"brake_peak_jerk_m_s3\":"<<brake_peak_j_;
    }
    out<<"}";std_msgs::msg::String message;message.data=out.str();diagnostics_pub_->publish(message);
  }
  std::string takeoffReadiness() const {
    Eigen::Vector3d p;
    if(lio_) {
      const double age=(node_->now()-rclcpp::Time(lio_->header.stamp)).seconds();
      const auto &v=lio_->pose.position;
      p={v.x,v.y,v.z};
      if(lio_->header.frame_id!=frame_ || !p.allFinite() || age<-.05 || age>timeout_)
        return "Waiting for fresh odom-frame LIO body pose";
    } else if(fresh()) p=odom_p_;
    else return "Waiting for localization";
    Eigen::Vector3d hover=p;hover.z()+=height_;
    if(fence_ && (!fence_->containsXY(p) || !fence_->contains(hover)))
      return "Takeoff/hover is outside the body/error-inset field; adjust placement and reinitialize localization";
    if(map_input_ && !map_input_->fresh()) return "Waiting for fresh point-cloud map";
    if(manager_.grid_map_->getInflateOccupancy(hover)) return "Hover point intersects inflated occupancy or planning limits";
    return "";
  }
  bool fieldFeedbackInside() {
    if(!fence_ || !execution_ || !enabled_ || phase_=="ERROR" || phase_=="STOPPED") return true;
    if(!fence_->actualBodyInside(odom_p_) || (lio_ && !fence_->actualBodyInside(lio_p_))) {
      fail("Measured vehicle envelope left the field margin; requesting Land");return false;
    }
    return true;
  }
  void tick() {
    if (execution_ && enabled_ && std::chrono::duration<double>(std::chrono::steady_clock::now()-seed_received_).count()>.6) {
      enabled_=false; fail("Offboard execution permission stopped");
    }
    const auto planning_epoch = [this] { return node_->now()+rclcpp::Duration::from_seconds(execution_ ? handover_ : 0.); };
    if (execution_ && !enabled_) {
      active_=pending_=false;
    } else if (!fresh()) {
      if (active_ || pending_ || (execution_ && enabled_ && behavior_!="HOLD")) fail("Odometry stopped or became invalid; planning cancelled");
    } else if (!fieldFeedbackInside()) {
      // A physical-envelope violation is not repaired by clamping a setpoint.
    } else if (map_input_ && !checkMapForTick(planning_epoch())) {
      // Keep publishing state; a sensor loss is never an empty-map fallback.
    } else if (execution_) {
      try {executionTick(planning_epoch());} catch(const std::exception &e) {fail(e.what());}
    } else if (pending_) {
      try { plan(planning_epoch(), true); } catch (const std::exception &e) { fail(e.what()); }
    } else if (active_) {
      auto &data = manager_.local_data_;
      const auto now = node_->now();
      const double elapsed = (now - data.start_time_).seconds();
      if (elapsed >= data.duration_) {
        if (final_segment_) { active_ = false; phase_ = "FINISHED"; }
        else fail("Local trajectory expired before a replacement was available");
      } else {
        const auto p = data.position_traj_.evaluateDeBoorT(std::max(0.,elapsed));
        if (elapsed > period_ && (!final_segment_ || (p - goal_).norm() > no_replan_)) {
          try { plan(planning_epoch(), false); } catch (const std::exception &e) { fail(e.what()); }
        }
      }
    } else if (phase_ == "WAIT_ODOMETRY") phase_ = "READY";
    std_msgs::msg::String state; state.data = phase_; state_pub_->publish(state);
    msg::ExecutionState status;status.header.frame_id=frame_;status.header.stamp=node_->now();
    status.execution_epoch=execution_epoch_;status.phase=phase_;execution_pub_->publish(status);
    taskFeedback();
    diagnostics();
  }
};
}  // namespace ego_planner

int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  int result = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("easyplanner");
    ego_planner::PlannerRuntime runtime(node);
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    std::cerr << "Planner startup failed: " << e.what() << std::endl; result = 1;
  }
  rclcpp::shutdown(); return result;
}
