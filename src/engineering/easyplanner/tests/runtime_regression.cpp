// Native runtime/producer regression only; never starts Offboard or an FCU client.
#define main easyplanner_unused_main
#include "../src/planner_node.cpp"
#undef main
#include <cassert>

namespace ego_planner {
class PlannerRuntimeRegression {
  static msg::MotionTrajectory line(const Eigen::Vector3d &p,const Eigen::Vector3d &v,
                                   const rclcpp::Time &epoch,int64_t id,bool final=false) {
    msg::MotionTrajectory m;m.behavior="MOVE";
    auto &b=m.position;b.header.frame_id="odom";b.header.stamp=epoch;
    b.start_time=epoch;b.execution_epoch=epoch;b.order=3;b.traj_id=id;b.final_segment=final;
    Eigen::MatrixXd q(3,6);for(int i=0;i<6;++i) q.col(i)=p+v*(i-1.);
    UniformBspline curve(q,3,1.);auto knots=curve.getKnot();
    b.knots.assign(knots.data(),knots.data()+knots.size());
    for(int i=0;i<6;++i) {geometry_msgs::msg::Point x;x.x=q(0,i);x.y=q(1,i);x.z=q(2,i);b.pos_pts.push_back(x);}
    m.yaw_times={0.};m.yaw_positions={-std::acos(-1.)/4};m.yaw_rates={0.};return m;
  }
  static void reset(PlannerRuntime &r,double age=1.,bool obstacle=false) {
    const auto now=r.node_->now();const Eigen::Vector3d p(.598,.501,.2),v(.03,-.03,0);
    const auto epoch=now-rclcpp::Duration::from_seconds(age);
    auto old=std::make_shared<MotionReference>(line(p-v*age,v,epoch,1),r.yaw_rate_,r.yaw_acc_);
    r.enabled_=r.active_=r.have_odom_=r.valid_odom_=true;r.pending_=false;
    r.execution_reference_=old;r.reference_history_={old};r.execution_epoch_=epoch;
    r.phase_="ACTIVE";r.behavior_="MOVE";r.final_segment_=false;r.publication_id_=1;
    r.seed_p_=r.odom_p_=r.lio_p_=p;r.odom_v_=v;r.seed_yaw_=r.odom_yaw_=-std::acos(-1.)/4;
    r.odom_yaw_rate_=0;r.odom_stamp_=now;r.scheduled_yaw_=old->yaw;
    r.goal_=r.pending_goal_=p+v.normalized();r.obstacle_stop_=false;
    r.departure_.reset();r.departure_reuses_=r.departure_invalidations_=0;
    r.departure_invalidation_reason_.clear();
    r.map_input_->map=std::make_shared<LocalObstacleMap>(r.map_input_->map->config());
    r.manager_.grid_map_->map=r.map_input_->map;
    r.map_input_->map->update(obstacle ? std::vector<Eigen::Vector3d>{{.03,.03,.2}} :
                                       std::vector<Eigen::Vector3d>{},p,now.seconds());
  }
  static msg::MotionTrajectory continuation(PlannerRuntime &r,const rclcpp::Time &epoch) {
    const auto start=r.execution_reference_->at(epoch);
    return line(start.p,start.v,epoch,2);
  }
  static void submit(PlannerRuntime &r,const msg::MotionTrajectory &m) {
    r.emit(m.position,YawTrajectory{m.yaw_times,m.yaw_positions,m.yaw_rates},m.behavior);
  }
  static void stageDeparture(PlannerRuntime &r) {
    reset(r);r.execution_reference_.reset();r.reference_history_.clear();
    r.active_=false;r.odom_v_.setZero();r.phase_="READY";r.behavior_="HOLD";
    r.goal_=r.pending_goal_=r.seed_p_+Eigen::Vector3d(1.,1.,0.);
    assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true));
    assert(r.phase_=="TURN" && r.departure_);
  }
  static void movingExit(PlannerRuntime &r,const Eigen::Vector3d &obstacle) {
    reset(r);const auto now=r.node_->now();
    auto old=std::make_shared<MotionReference>(line({.8,1.,.2},{.2,0.,0.},
        now-rclcpp::Duration::from_seconds(1.),1),r.yaw_rate_,r.yaw_acc_);
    old->yaw.positions={0.};
    r.execution_reference_=old;r.reference_history_={old};
    r.seed_p_=r.odom_p_=r.lio_p_={1.,1.,.2};r.odom_v_={.2,0.,0.};
    r.seed_yaw_=r.odom_yaw_=0.;r.goal_=r.pending_goal_={2.9,1.,.2};
    r.checked_revision_=0;
    r.map_input_->map->update({obstacle},r.odom_p_,now.seconds()+1e-6);
  }
  static void finishTurn(PlannerRuntime &r) {
    auto hold=r.execution_reference_;const auto heading=hold->yaw.at(hold->end_time);
    hold->epoch=r.node_->now()-rclcpp::Duration::from_seconds(hold->end_time+.1);
    r.reference_history_={hold};r.odom_yaw_=heading.position;r.odom_yaw_rate_=0.;
    r.odom_v_.setZero();r.odom_stamp_=r.node_->now();
    r.settled_since_=r.node_->now().seconds()-r.stable_s_-.1;
    r.map_input_->map->update({},r.odom_p_,r.node_->now().seconds());
  }
 public:
  static void run(PlannerRuntime &r) {
    assert(r.execution_ && r.map_input_ && r.fence_);
    // Positive control: valid new curve, exact PVA and safe executed prefix.
    reset(r);auto old=r.execution_reference_;
    auto epoch=r.node_->now()+rclcpp::Duration::from_seconds(.1);
    auto next=continuation(r,epoch);submit(r,next);
    assert(r.phase_=="ACTIVE" && r.execution_reference_!=old);

    // The discovered bug: current/future points clear, old interior collides.
    reset(r,1.,true);old=r.execution_reference_;
    const auto clock=r.node_->now();epoch=clock+rclcpp::Duration::from_seconds(.1);
    next=continuation(r,epoch);MotionReference candidate(next,r.yaw_rate_,r.yaw_acc_);
    assert(!r.manager_.grid_map_->getInflateOccupancy(old->at(clock).p));
    assert(!r.manager_.grid_map_->getInflateOccupancy(old->at(epoch).p));
    assert(r.manager_.grid_map_->curveClear(candidate.positionCurve()));
    assert(!r.timelineClear(clock,epoch));
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old && r.reference_history_.size()==1);

    // Expiration is a contract violation even when endpoint PVA matches after
    // clamping. Catch it at the producer, before the sampler must reject it.
    reset(r,2.95);old=r.execution_reference_;
    next=continuation(r,r.node_->now()+rclcpp::Duration::from_seconds(.1));
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old);

    // A future queued predecessor, not just the currently active curve.
    reset(r);const auto begin=r.node_->now();
    submit(r,continuation(r,begin+rclcpp::Duration::from_seconds(.1)));
    assert(r.phase_=="ACTIVE");
    submit(r,continuation(r,begin+rclcpp::Duration::from_seconds(.2)));
    assert(r.phase_=="ACTIVE" && r.reference_history_.size()==3);
    old=r.execution_reference_;
    r.map_input_->map->update({{.03,.03,.2}},r.odom_p_,r.node_->now().seconds());
    next=continuation(r,begin+rclcpp::Duration::from_seconds(.3));
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old && r.reference_history_.size()==3);

    // Numerical boundaries and late activation use the same policy at both ends.
    reset(r);old=r.execution_reference_;
    next=continuation(r,r.node_->now()+rclcpp::Duration::from_seconds(.1));
    for(auto &p:next.position.pos_pts) p.x+=.01;
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old);
    reset(r);old=r.execution_reference_;
    next=continuation(r,r.node_->now()+rclcpp::Duration::from_seconds(.1));next.yaw_positions[0]+=.1;
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old);
    reset(r);old=r.execution_reference_;
    next=continuation(r,r.node_->now()-rclcpp::Duration::from_seconds(.01));
    submit(r,next);assert(r.phase_=="ERROR" && r.execution_reference_==old);

    // The first stationary command still joins the original hover seed.
    reset(r);r.execution_reference_.reset();r.reference_history_.clear();r.odom_v_.setZero();
    next=line(r.seed_p_,Eigen::Vector3d::Zero(),r.node_->now()+rclcpp::Duration::from_seconds(.1),1,true);
    submit(r,next);assert(r.phase_=="ACTIVE" && r.execution_reference_);

    // Optimization rejection is not automatically a source failure: keep the
    // safe old route, or submit a checked smooth stop before its expiry.
    reset(r);old=r.execution_reference_;
    r.planningRejected(false,"synthetic retime budget rejection");
    assert(r.phase_=="ACTIVE" && r.execution_reference_==old);
    reset(r,2.6);old=r.execution_reference_;
    r.planningRejected(false,"synthetic retime budget rejection near expiry");
    assert(r.phase_=="BRAKE" && r.execution_reference_!=old && !r.obstacle_stop_);
    // Advance the test fixture to the actually settled end of that same stop.
    // The runtime must resume the retained goal, not silently stay BLOCKED.
    const auto stopped=r.execution_reference_->at(r.execution_reference_->duration);
    const auto stopped_yaw=r.execution_reference_->yaw.at(r.execution_reference_->end_time);
    r.execution_reference_->epoch=r.node_->now()-rclcpp::Duration::from_seconds(r.execution_reference_->end_time+.1);
    r.reference_history_={r.execution_reference_};
    r.odom_p_=r.lio_p_=stopped.p;r.odom_v_.setZero();r.odom_yaw_=stopped_yaw.position;r.odom_yaw_rate_=0.;
    r.odom_stamp_=r.node_->now();r.settled_since_=r.node_->now().seconds()-r.stable_s_-.1;
    r.map_input_->map->update({},stopped.p,r.node_->now().seconds());
    r.executionTick(r.node_->now()+rclcpp::Duration::from_seconds(.1));
    assert(r.phase_=="ACTIVE" || r.phase_=="TURN");
    // If that stationary retry is also rejected, hold BLOCKED instead of
    // issuing an unbounded loop of automatic retries or abandoning the source.
    reset(r,2.6);r.planningRejected(false,"synthetic moving rejection");
    r.planningRejected(true,"synthetic stationary retry rejected");
    assert(r.phase_=="BRAKE" && r.obstacle_stop_);

    // Flight 20261028_214842: remaining old leg clear, but its MOVING exit
    // cannot stop before newly observed inflation. It must not keep advancing
    // merely because optimization failed and the old segment has time left.
    movingExit(r,{2.15,1.,.2});old=r.execution_reference_;
    assert(r.timelineClear(r.node_->now()));
    assert(!r.exitClear(old->positionCurve(),false));
    r.planningRejected(false,"synthetic optimizer rejection with unsafe exit");
    assert(r.phase_=="BRAKE" && r.obstacle_stop_ && r.execution_reference_!=old);
    assert(r.manager_.grid_map_->curveClear(r.execution_reference_->positionCurve()));

    // Separately, a newly observed occupied final goal must stop the current
    // approach even when BOTH old leg and stopping continuation remain clear.
    // Exercise the live map-revision entry, not just the rejection helper.
    movingExit(r,{2.4,1.,.2});old=r.execution_reference_;
    r.goal_=r.pending_goal_={2.5,1.,.2};
    assert(r.timelineClear(r.node_->now()) && r.exitClear(old->positionCurve(),false));
    assert(!r.obstacleCheck(r.node_->now()+rclcpp::Duration::from_seconds(.1)));
    assert(r.phase_=="BRAKE" && r.obstacle_stop_ && r.execution_reference_!=old);
    assert(r.manager_.grid_map_->curveClear(r.execution_reference_->positionCurve()));

    // Map updates must also revalidate a non-final exit before the next
    // periodic optimization. A safe replanned route OR checked braking is OK.
    movingExit(r,{2.15,1.,.2});old=r.execution_reference_;
    r.obstacleCheck(r.node_->now()+rclcpp::Duration::from_seconds(.1));
    assert(r.execution_reference_!=old && r.phase_!="ERROR");
    assert(r.manager_.grid_map_->curveClear(r.execution_reference_->positionCurve()));
    assert(r.exitClear(r.execution_reference_->positionCurve(),r.execution_reference_->final));

    // Align to ONE checked route, then execute that exact geometry at a fresh
    // epoch. Harmless map updates must not produce optimizer-driven yaw chatter.
    stageDeparture(r);const auto chosen=r.departure_->state.local.position_traj_.getControlPoint();
    const double duration=r.departure_->state.local.duration_;
    finishTurn(r);const auto activation=r.node_->now()+rclcpp::Duration::from_seconds(.1);
    assert(r.plan(activation,true));
    assert(r.phase_=="ACTIVE" && !r.departure_ && r.departure_reuses_==1);
    assert(r.departure_invalidation_reason_.empty());
    assert((r.manager_.local_data_.position_traj_.getControlPoint()-chosen).norm()<1e-12);
    assert(r.manager_.local_data_.start_time_==activation && r.manager_.local_data_.duration_==duration);

    // A changed departure direction after the main TURN has settled may be
    // corrected during MOVE. Reproduce the 51/60 correction angles, both signs;
    // retain the exact position curve and continuous bounded yaw at activation.
    const auto offsetDeparture=[&](double degrees) {
      stageDeparture(r);finishTurn(r);
      const CurveHeading h(r.yaw_rate_,r.yaw_acc_,r.heading_lookahead_,r.manager_.pp_.max_vel_);
      const double entry=h.entryHeading(r.departure_->state.local.position_traj_,r.odom_yaw_);
      const double yaw=entry-degrees*std::acos(-1.)/180.;
      r.execution_reference_->yaw=YawTrajectory::hold(yaw);r.odom_yaw_=yaw;
      return yaw;
    };
    for(double degrees:{5.14,-5.14,9.09,-9.09,9.99,-9.99}) {
      const double yaw=offsetDeparture(degrees);
      const auto geometry=r.departure_->state.local.position_traj_.getControlPoint();
      const auto previous=r.execution_reference_;
      const auto epoch=r.node_->now()+rclcpp::Duration::from_seconds(.1);
      assert(r.plan(epoch,true) && r.phase_=="ACTIVE" && r.behavior_=="MOVE");
      assert((r.manager_.local_data_.position_traj_.getControlPoint()-geometry).norm()<1e-12);
      assert(std::abs(wrapYaw(r.execution_reference_->yaw.at(0.).position-yaw))<1e-12);
      assert(std::abs(r.execution_reference_->yaw.at(0.).rate)<1e-12);
      assert(boundaryDifference(r.execution_reference_->at(0.),previous->at(epoch))<1e-12);
      r.execution_reference_->yaw.validate(r.yaw_rate_,r.yaw_acc_);
      const auto later=r.execution_reference_->yaw.at(.5);
      assert(wrapYaw(later.position-yaw)*degrees>0.); // correction actually starts
    }
    for(double degrees:{10.01,-10.01,25.}) {
      offsetDeparture(degrees);
      assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true));
      assert(r.phase_=="TURN" && r.behavior_=="TURN");
    }
    // Do not loosen the original actual-stability gate, initial departure or
    // measured heading check simply because the reference angle is close.
    offsetDeparture(9.09);r.settled_since_=-1.;
    assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true) && r.phase_=="TURN");
    offsetDeparture(9.09);r.behavior_="HOLD";r.phase_="READY";
    assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true) && r.phase_=="TURN");
    offsetDeparture(9.09);r.odom_yaw_-=2.*std::acos(-1.)/180.;
    assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true) && r.phase_=="TURN");

    // A newly observed obstruction invalidates staging; the old geometry may
    // not be emitted just because the aircraft has finished turning.
    stageDeparture(r);auto staged=r.departure_->state.local.position_traj_;
    finishTurn(r);r.map_input_->map->update({staged.evaluateDeBoorT(staged.getTimeSum()*.6)},
                                           r.odom_p_,r.node_->now().seconds()+1e-6);
    assert(!r.manager_.grid_map_->curveClear(staged));
    r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true);
    assert(r.departure_invalidations_==1 && r.departure_reuses_==0);
    assert(r.departure_invalidation_reason_=="route_not_clear");
    assert(r.phase_=="BLOCKED" && r.behavior_=="HOLD" && !r.departure_);
    if(r.phase_=="ACTIVE")assert(r.manager_.grid_map_->curveClear(r.execution_reference_->positionCurve()));

    // Changing a mission goal while turning must replace, not borrow, staging.
    stageDeparture(r);finishTurn(r);r.pending_goal_=r.seed_p_+Eigen::Vector3d(1.2,.9,0.);
    const auto requested=r.pending_goal_;
    assert(r.plan(r.node_->now()+rclcpp::Duration::from_seconds(.1),true));
    assert((r.goal_-requested).norm()<1e-12 && r.departure_reuses_==0);
    if(r.departure_)assert((r.departure_->goal-requested).norm()<1e-12);
    // Cancellation/permission loss discards staging with the execution epoch.
    trajectory_msgs::msg::MultiDOFJointTrajectory cancelled;r.seed(cancelled);
    assert(!r.departure_ && r.phase_=="STOPPED" && !r.enabled_);
    std::cout<<"PASS staged departure: exact geometry/time rebase, harmless map updates, new obstacle, new goal, permission loss\n";
    std::cout<<"PASS runtime submission: old-prefix collision, queued handovers, lifetime, PVA/yaw, late activation, hover seed, keep/checked-stop rejection\n";
  }
};
} // namespace ego_planner
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("easyplanner");
  ego_planner::PlannerRuntime runtime(node);
  ego_planner::PlannerRuntimeRegression::run(runtime);
  rclcpp::shutdown();return 0;
}
