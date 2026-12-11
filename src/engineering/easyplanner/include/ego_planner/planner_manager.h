#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <ego_planner/free_space.h>
#include <ego_planner/curve_heading.h>
#include <ego_planner/trajectory_quality.h>
#include <optional>
#include <traj_utils/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>

namespace ego_planner
{

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class EGOPlannerManager
  {
    // SECTION stable
  public:
    EGOPlannerManager();
    ~EGOPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit, bool flag_randomPolyTraj, const rclcpp::Time &epoch, bool terminal_rest = false,
                       const std::vector<Eigen::Vector3d> *guide=nullptr);
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);

    void initPlanModules(rclcpp::Node::SharedPtr &node, PlanningVisualization::Ptr vis = NULL);

    void deliverTrajToOptimizer(void) { bspline_optimizer_->setSwarmTrajs(&swarm_trajs_buf_); };

    void setDroneIdtoOpt(void) { bspline_optimizer_->setDroneId(pp_.drone_id); }

    double getSwarmClearance(void) { return bspline_optimizer_->getSwarmClearance(); }

    bool checkCollision(int drone_id);
    bool horizontalNormLimits() const {return horizontal_norm_limits_;}
    double jerkLimit() const {return max_jerk_;}
    // Opt in only for the executing wrapper; existing native/preview callers
    // retain the original translation-only feasibility contract.
    void configureCurveHeading(double rate,double acceleration,double lookahead) {
      curve_heading_.emplace(rate,acceleration,lookahead,pp_.max_vel_);
    }
    double headingTimeScale() const {return heading_time_scale_;}
    double localTimingGain() const {return local_timing_gain_;}
    void configureArrivalTolerance(double value) {arrival_tolerance_=value;}
    ExecutionPreference executionPreference(bool final) const {
      return {curve_heading_?tracking_response_:0.,arrival_tolerance_,final,
              curve_heading_ && tracking_response_>0.?curve_heading_->rateLimit():0.};
    }
    bool guidedSeed() const {return guided_seed_;}
    double executionCostValue() const {return execution_cost_;}
    // Copyable committed planning data. Candidate generation may mutate the
    // native manager internally, but the runtime publishes/commits it atomically.
    struct PlanningState {GlobalTrajData global;LocalTrajData local;double heading_scale;double timing_gain{1.};bool guided{false};double cost{0.};};
    PlanningState planningState() const {return {global_data_,local_data_,heading_time_scale_,local_timing_gain_,guided_seed_,execution_cost_};}
    void restorePlanningState(const PlanningState &s) {
      global_data_=s.global;local_data_=s.local;heading_time_scale_=s.heading_scale;
      local_timing_gain_=s.timing_gain;
      guided_seed_=s.guided;execution_cost_=s.cost;
    }
    

    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;
    SwarmTrajData swarm_trajs_buf_;

  private:
    /* main planning algorithms & modules */
    PlanningVisualization::Ptr visualization_;

    // ros::Publisher obj_pub_; //zx-todo 

    BsplineOptimizer::Ptr bspline_optimizer_;

    int continous_failures_count_{0};
    bool first_plan_{true}, force_polynomial_{false};
    bool terminal_rest_{false}, horizontal_norm_limits_{false};
    double max_jerk_{0.};
    std::optional<CurveHeading> curve_heading_;
    double heading_time_scale_{1.};
    bool local_time_allocation_{false};
    double local_timing_gain_{1.};
    double tracking_response_{0.},arrival_tolerance_{.04},execution_cost_{0.};
    bool guided_seed_{false};
    rclcpp::Clock::SharedPtr clock_;

    void updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now);

    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<EGOPlannerManager> Ptr;

    // !SECTION
  };
} // namespace ego_planner

#endif
