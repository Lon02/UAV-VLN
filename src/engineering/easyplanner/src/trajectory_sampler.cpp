// Native EGO sampling, generic ROS reference output. No MAVROS publisher.
#include <ego_planner/motion_reference.h>
#include <ego_planner/msg/execution_state.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>
#include <std_msgs/msg/string.hpp>
#include <deque>

namespace ego_planner {
class TrajectorySampler : public rclcpp::Node {
  using Reference=trajectory_msgs::msg::MultiDOFJointTrajectory;
  using Steady=std::chrono::steady_clock;
 public:
  TrajectorySampler():Node("easyplanner_trajectory_sampler") {
    frame_=declare_parameter("frame_id", "odom");
    const double hz=declare_parameter("publish_hz",50.);
    if (!std::isfinite(hz) || hz<10.) throw std::invalid_argument("Invalid sampler rate");
    rate_=declare_parameter("yaw_rate_limit_deg_s",30.)*std::acos(-1.)/180.;
    acceleration_=declare_parameter("yaw_acceleration_deg_s2",30.)*std::acos(-1.)/180.;
    if (!std::isfinite(rate_) || !std::isfinite(acceleration_) || rate_<=0. || acceleration_<=0.)
      throw std::invalid_argument("Invalid angular limits");
    auto latched=rclcpp::QoS(1).transient_local();
    reference_pub_=create_publisher<Reference>("offboard/reference",1);
    status_pub_=create_publisher<std_msgs::msg::String>("planning/sampler_state",latched);
    seed_sub_=create_subscription<Reference>("offboard/tracking_seed",latched,
      [this](Reference::ConstSharedPtr m) { seed(*m); });
    spline_sub_=create_subscription<msg::MotionTrajectory>("planning/trajectory",10,
      [this](msg::MotionTrajectory::ConstSharedPtr m) { trajectory(*m); });
    state_sub_=create_subscription<msg::ExecutionState>("planning/execution_state",1,
      [this](msg::ExecutionState::ConstSharedPtr m) {
        if (!enabled_ || rclcpp::Time(m->execution_epoch)!=epoch_) return;
        double age=(now()-rclcpp::Time(m->header.stamp)).seconds();
        if (m->header.frame_id!=frame_ || age<-.05 || age>.5) { fail("Invalid planner heartbeat"); return; }
        if (rclcpp::Time(m->header.stamp)<=last_heartbeat_stamp_) return;
        if (m->phase=="ERROR" || m->phase=="STOPPED") { fail("Planner entered "+m->phase); return; }
        if (m->phase=="READY" && (current_ || !pending_.empty())) {
          // Different topics can arrive out of order: a READY heartbeat sent
          // before the first trajectory is not a planner restart.
          if(rclcpp::Time(m->header.stamp)<=first_trajectory_stamp_) return;
          fail("Planner lost its active trajectory or restarted");return;
        }
        if (m->phase!="READY" && m->phase!="ACTIVE" && m->phase!="FINISHED" && m->phase!="BLOCKED" && m->phase!="TURN" && m->phase!="BRAKE" && m->phase!="SETTLING") return;
        last_heartbeat_stamp_=rclcpp::Time(m->header.stamp); heartbeat_=Steady::now();
      });
    timer_=create_wall_timer(std::chrono::duration<double>(1./hz),[this] { tick(); });
  }
 private:
  std::string frame_,phase_{"IDLE"};
  bool enabled_{false},failed_{false};
  rclcpp::Time epoch_{0,0,RCL_ROS_TIME},last_ros_{0,0,RCL_ROS_TIME},last_heartbeat_stamp_{0,0,RCL_ROS_TIME};
  rclcpp::Time first_trajectory_stamp_{0,0,RCL_ROS_TIME};
  Steady::time_point seed_received_,heartbeat_,last_tick_;
  PVA seed_;
  double rate_,acceleration_;
  YawState seed_yaw_,yaw_state_;
  int64_t last_id_{-1};
  std::shared_ptr<MotionReference> current_;
  std::deque<std::shared_ptr<MotionReference>> pending_;
  rclcpp::Publisher<Reference>::SharedPtr reference_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<Reference>::SharedPtr seed_sub_;
  rclcpp::Subscription<msg::MotionTrajectory>::SharedPtr spline_sub_;
  rclcpp::Subscription<msg::ExecutionState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  void fail(const std::string &reason) {
    if (!enabled_ || failed_) return;
    failed_=true;phase_="ERROR";
    Reference invalid;invalid.header.frame_id=frame_;invalid.header.stamp=epoch_;
    invalid.joint_names={"base_link"};reference_pub_->publish(invalid);
    RCLCPP_ERROR(get_logger(),"Reference source failed: %s; Offboard must request Land",reason.c_str());
  }
  void seed(const Reference &m) {
    seed_received_=Steady::now();
    if (m.points.empty()) {
      enabled_=false;phase_="IDLE";current_.reset();pending_.clear();return;
    }
    const rclcpp::Time epoch(m.header.stamp);
    if (enabled_ && epoch==epoch_) return; // Permission heartbeat, NOT a restart.
    epoch_=epoch;enabled_=true;failed_=false;phase_="READY";
    last_id_=-1;current_.reset();pending_.clear();heartbeat_=last_tick_=Steady::now();
    first_trajectory_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);
    last_ros_=now();last_heartbeat_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);
    if (m.header.frame_id!=frame_ || m.joint_names!=std::vector<std::string>{"base_link"} ||
        m.points.size()!=1 || m.points[0].transforms.size()!=1 || epoch.nanoseconds()<=0) {
      fail("Invalid tracking seed");return;
    }
    auto &t=m.points[0].transforms[0];
    seed_.p=Eigen::Vector3d(t.translation.x,t.translation.y,t.translation.z);
    seed_.v.setZero();seed_.a.setZero();
    Eigen::Quaterniond q(t.rotation.w,t.rotation.x,t.rotation.y,t.rotation.z);
    if (!seed_.p.allFinite() || !q.coeffs().allFinite() || std::abs(q.norm()-1.)>.05) {
      fail("Invalid tracking seed pose");return;
    }
    q.normalize();auto r=q.toRotationMatrix();seed_yaw_={std::atan2(r(1,0),r(0,0)),0.,0.};yaw_state_=seed_yaw_;
  }
  void trajectory(const msg::MotionTrajectory &motion) {
    const auto &m=motion.position;
    if (!enabled_ || failed_ || rclcpp::Time(m.execution_epoch)!=epoch_ || m.traj_id<=last_id_) return;
    try {
      if (m.header.frame_id!=frame_) throw std::invalid_argument("Spline frame mismatch");
      auto next=std::make_shared<MotionReference>(motion,rate_,acceleration_);
      if (next->epoch<=now()) throw std::invalid_argument("Spline arrived after its scheduled activation");
      auto previous=pending_.empty() ? current_ : pending_.back();
      const auto expected=validateMotionHandover(*next,previous.get(),seed_,seed_yaw_);
      const auto start=next->at(0.);
      const double dp=(start.p-expected.p).norm(),dv=(start.v-expected.v).norm(),da=(start.a-expected.a).norm();
      RCLCPP_INFO(get_logger(),"Handover id=%ld lead=%.4fs P/V/A mismatch=%.3g/%.3g/%.3g",
        next->id,(next->epoch-now()).seconds(),dp,dv,da);
      if(last_id_<0) first_trajectory_stamp_=rclcpp::Time(m.header.stamp);
      pending_.push_back(next);last_id_=next->id;
    } catch (const std::exception &e) { fail(e.what()); }
  }
  void tick() {
    const auto clock=Steady::now();const auto ros=now();
    if (enabled_ && !failed_) {
      if (std::chrono::duration<double>(clock-last_tick_).count()>.3 || ros<last_ros_ ||
          (ros-last_ros_).seconds()>.3) fail("Sampling clock stalled or jumped");
      else if (std::chrono::duration<double>(clock-seed_received_).count()>.6) fail("Offboard permission stopped");
      else if (std::chrono::duration<double>(clock-heartbeat_).count()>.5) fail("Planner heartbeat stopped");
      if (!failed_) {
        while (!pending_.empty() && pending_.front()->epoch<=ros) {
          current_=pending_.front();pending_.pop_front();
        }
        PVA ref=seed_;
        yaw_state_=seed_yaw_;
        if (current_) {
          const double t=(ros-current_->epoch).seconds();
          if (t>=current_->end_time && !current_->final) fail("Non-final segment expired without replacement");
          else {
            ref=current_->at(t);yaw_state_=current_->yaw.at(t);
            phase_=t<current_->end_time ? current_->behavior : "HOLD";
          }
        }
        if (!failed_) {
          publish(ref,ros);
        }
      }
    }
    last_tick_=clock;last_ros_=ros;
    std_msgs::msg::String state;state.data=phase_;status_pub_->publish(state);
  }
  void publish(const PVA &pva,const rclcpp::Time &clock) {
    Reference out;out.header.frame_id=frame_;out.header.stamp=epoch_;out.joint_names={"base_link"};
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint p;
    geometry_msgs::msg::Transform t;geometry_msgs::msg::Twist v,a;
    t.translation.x=pva.p.x();t.translation.y=pva.p.y();t.translation.z=pva.p.z();
    t.rotation.z=std::sin(yaw_state_.position/2);t.rotation.w=std::cos(yaw_state_.position/2);
    v.linear.x=pva.v.x();v.linear.y=pva.v.y();v.linear.z=pva.v.z();
    v.angular.z=yaw_state_.rate;
    a.angular.z=yaw_state_.acceleration;
    a.linear.x=pva.a.x();a.linear.y=pva.a.y();a.linear.z=pva.a.z();
    p.transforms={t};p.velocities={v};p.accelerations={a};p.time_from_start=clock-epoch_;
    out.points={p};reference_pub_->publish(out);
  }
};
} // namespace ego_planner
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try { rclcpp::spin(std::make_shared<ego_planner::TrajectorySampler>()); }
  catch (const std::exception &e) { std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1; }
  rclcpp::shutdown();return 0;
}
