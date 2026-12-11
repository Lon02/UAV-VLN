#include <ego_planner/map_input.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cstring>

namespace ego_planner {
MapInput::MapInput(const rclcpp::Node::SharedPtr &node,const std::string &frame,const FieldConfig &field):node_(node),frame_(frame) {
  auto number=[&](const char *key,double value) {return node_->declare_parameter(key,value);};
  auto vector=[&](const char *key,const std::vector<double> &value)->Eigen::Vector3d {
    const auto v=node_->declare_parameter(key,value);
    if(v.size()!=3) throw std::invalid_argument(std::string(key)+" must contain 3 numbers");
    return {v[0],v[1],v[2]};
  };
  LocalMapConfig config;
  config.minimum=field.odomMin();config.maximum=field.odomMax();
  outline_floor_=config.minimum.z();
  const double below=number("map/storage_padding_below",0.);
  if(!std::isfinite(below) || below<0.) throw std::invalid_argument("Invalid map storage padding");
  config.minimum.z()-=below;
  config.local_half_size=vector("map/local_half_size",{2.,2.,2.});
  config.resolution=number("map/resolution",.1);
  config.retention_s=number("map/retention_s",0.);
  const auto &v=field.vehicle;body_x_=v.half_x;body_y_=v.half_y;body_below_=v.below;body_above_=v.above;
  observation_range_=number("map/observation_range",2.5);
  if(!std::isfinite(observation_range_) || observation_range_<=0.) throw std::invalid_argument("Invalid observation range");
  timeout_=number("map/timeout",.5);pose_slop_=number("map/pose_slop",.06);
  if(!std::isfinite(timeout_) || !std::isfinite(pose_slop_) || timeout_<=0. || pose_slop_<=0.)
    throw std::invalid_argument("Map timing must be positive");
  // Obstacle padding is independently configurable; do not shrink the field's
  // whole-body/tracking inset when changing the map visualization/test policy.
  config.inflation_xy=number("map/inflation_xy",v.clearanceXY());
  config.inflation_down=number("map/inflation_down",v.clearanceDown());
  config.inflation_up=number("map/inflation_up",v.clearanceUp());
  // A center reference represents the complete body. Supplement any existing
  // vertical voxel inflation rather than counting the body twice.
  config.query_below=std::max(0.,v.clearanceUp()-config.inflation_up);
  config.query_above=std::max(0.,v.clearanceDown()-config.inflation_down);
  map=std::make_shared<LocalObstacleMap>(config);
  tf_=std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  listener_=std::make_unique<tf2_ros::TransformListener>(*tf_,node_,false);
  auto sensor=rclcpp::SensorDataQoS().keep_last(1);
  pose_sub_=node_->create_subscription<geometry_msgs::msg::PoseStamped>("localization/pose",sensor,
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
      const auto &p=m->pose.position;const auto &q=m->pose.orientation;
      Eigen::Quaterniond r(q.w,q.x,q.y,q.z);
      if(m->header.frame_id!=frame_ || rclcpp::Time(m->header.stamp).nanoseconds()<=0 ||
         !Eigen::Vector3d(p.x,p.y,p.z).allFinite() || !r.coeffs().allFinite() || std::abs(r.norm()-1.)>.05) return;
      if(!poses_.empty() && rclcpp::Time(m->header.stamp)<=rclcpp::Time(poses_.back().header.stamp)) return;
      poses_.push_back(*m);
      while(poses_.size()>30) poses_.pop_front();
      update();
    });
  cloud_sub_=node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    node_->declare_parameter("map/cloud_topic","/cloud_registered"),sensor,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {pending_=m;update();});
  raw_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>("planning/map/occupied",1);
  inflated_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>("planning/map/inflated",1);
  window_pub_=node_->create_publisher<visualization_msgs::msg::MarkerArray>("planning/map/bounds",rclcpp::QoS(1).transient_local());
  state_pub_=node_->create_publisher<std_msgs::msg::String>("planning/map_state",1);
  timer_=node_->create_wall_timer(std::chrono::milliseconds(200),[this] {update();publish();});
}
bool MapInput::fresh() const {return map->fresh(node_->now().seconds(),timeout_);}
void MapInput::update() {
  if(!pending_ || poses_.empty()) return;
  const auto cloud=pending_;const rclcpp::Time stamp(cloud->header.stamp);
  if(stamp.seconds()<=map->stamp()) {pending_.reset();return;}
  const double age=(node_->now()-stamp).seconds();
  if(stamp.nanoseconds()<=0 || age<-.05 || age>timeout_) {detail_="Cloud timestamp is stale/invalid";pending_.reset();return;}
  auto closest=poses_.begin();double distance=std::numeric_limits<double>::infinity();
  for(auto i=poses_.begin();i!=poses_.end();++i) {
    const double d=std::abs((rclcpp::Time(i->header.stamp)-stamp).seconds());
    if(d<distance) {distance=d;closest=i;}
  }
  if(distance>pose_slop_) {detail_="Waiting for scan-time body pose";return;}
  try {
    Eigen::Isometry3d transform=Eigen::Isometry3d::Identity();
    if(cloud->header.frame_id!=frame_) {
      const auto t=static_cast<const tf2::BufferCore &>(*tf_).lookupTransform(
        frame_,cloud->header.frame_id,tf2::TimePoint(std::chrono::nanoseconds(stamp.nanoseconds())));
      const auto &v=t.transform.translation;const auto &q=t.transform.rotation;
      Eigen::Quaterniond r(q.w,q.x,q.y,q.z);
      if(!r.coeffs().allFinite() || std::abs(r.norm()-1.)>.05) throw std::runtime_error("Invalid cloud transform");
      if(!Eigen::Vector3d(v.x,v.y,v.z).allFinite()) throw std::runtime_error("Invalid cloud translation");
      transform.linear()=r.normalized().toRotationMatrix();transform.translation()=Eigen::Vector3d(v.x,v.y,v.z);
    }
    if(cloud->height==0 || cloud->width==0 || cloud->is_bigendian || cloud->point_step==0 ||
       cloud->row_step<size_t(cloud->width)*cloud->point_step || cloud->data.size()<size_t(cloud->height)*cloud->row_step)
      throw std::runtime_error("Empty or malformed point cloud");
    // PointCloud2Iterator checks field names but not types: require FLOAT32 XYZ.
    for(const auto *name:{"x","y","z"}) {
      auto field=std::find_if(cloud->fields.begin(),cloud->fields.end(),[&](const auto &f) {return f.name==name;});
      if(field==cloud->fields.end() || field->datatype!=sensor_msgs::msg::PointField::FLOAT32 ||
         field->count!=1 || field->offset+sizeof(float)>cloud->point_step)
        throw std::runtime_error("Cloud requires FLOAT32 XYZ fields");
    }
    const auto &p=closest->pose.position;const auto &q=closest->pose.orientation;
    const Eigen::Vector3d body(p.x,p.y,p.z);const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    std::vector<Eigen::Vector3d> points;points.reserve(size_t(cloud->height)*cloud->width);
    // Respect row padding (FAST-LIO uses height=1, but the standard also allows organized clouds).
    size_t finite=0;
    uint32_t offsets[3];for(int k=0;k<3;++k) for(const auto &f:cloud->fields)
      if(f.name==std::string(1,"xyz"[k])) offsets[k]=f.offset;
    for(size_t row=0;row<cloud->height;++row) for(size_t col=0;col<cloud->width;++col) {
      float xyz[3];const auto *data=cloud->data.data()+row*cloud->row_step+col*cloud->point_step;
      for(int k=0;k<3;++k) std::memcpy(&xyz[k],data+offsets[k],sizeof(float));
      Eigen::Vector3d local(xyz[0],xyz[1],xyz[2]);if(!local.allFinite()) continue;++finite;
      const Eigen::Vector3d world=transform*local;
      if((world-body).squaredNorm()>observation_range_*observation_range_) continue;
      const Eigen::Vector3d relative=rotation.normalized().conjugate()*(world-body);
      if(std::abs(relative.x())<=body_x_ && std::abs(relative.y())<=body_y_ &&
         relative.z()>=-body_below_ && relative.z()<=body_above_) continue;
      points.push_back(world);
    }
    if(!finite) throw std::runtime_error("Point cloud contains no finite returns");
    map->update(points,body,stamp.seconds());detail_="OK";pending_.reset();
  } catch(const tf2::TransformException &) {detail_="Waiting for cloud-to-odom TF";}
    catch(const std::exception &e) {detail_=e.what();map->invalidate();pending_.reset();}
}
void MapInput::publish() {
  auto header=std_msgs::msg::Header();header.frame_id=frame_;header.stamp=rclcpp::Time(int64_t(map->stamp()*1e9));
  auto cloud=[&](bool expanded,const auto &publisher) {
    if(publisher->get_subscription_count()==0) return;
    const auto points=map->voxels(expanded);sensor_msgs::msg::PointCloud2 message;message.header=header;
    sensor_msgs::PointCloud2Modifier modifier(message);modifier.setPointCloud2FieldsByString(1,"xyz");modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(message,"x"),y(message,"y"),z(message,"z");
    for(const auto &p:points) {*x=p.x();*y=p.y();*z=p.z();++x;++y;++z;}publisher->publish(message);
  };
  cloud(false,raw_pub_);cloud(true,inflated_pub_);
  visualization_msgs::msg::MarkerArray markers;
  // A ground-plane outline stays readable beside the raw 3-D obstacles.
  // Its XY range is the actual local query extent, clipped to storage bounds.
  if(map->valid()) {
    const auto lo=map->queryMin(),hi=map->queryMax();
    visualization_msgs::msg::Marker m;m.header=header;m.ns="local_query_window";m.id=0;
    m.type=m.LINE_STRIP;m.action=m.ADD;m.pose.orientation.w=1.;m.scale.x=.015;
    m.color.r=.55;m.color.g=.58;m.color.b=.62;m.color.a=.8;
    for(int corner:{0,1,3,2,0}) {
      geometry_msgs::msg::Point p;p.x=(corner&1)?hi.x():lo.x();p.y=(corner&2)?hi.y():lo.y();
      p.z=outline_floor_;m.points.push_back(p);
    }
    markers.markers.push_back(m);
  }
  visualization_msgs::msg::Marker status;status.header.frame_id=frame_;status.header.stamp=node_->now();
  status.ns="map_health";status.id=0;status.type=status.TEXT_VIEW_FACING;
  status.action=fresh() ? status.DELETE : status.ADD;status.pose.orientation.w=1.;
  status.pose.position.z=.7;status.scale.z=.15;status.color.r=1.;status.color.g=.25;status.color.a=1.;
  status.text=map->valid() ? "MAP STALE" : "MAP NOT READY";
  markers.markers.push_back(status);
  window_pub_->publish(markers);
  std::ostringstream state;state<<std::boolalpha<<"{\"fresh\":"<<fresh()
    <<",\"stamp\":"<<std::fixed<<std::setprecision(9)<<map->stamp()<<",\"occupied\":"<<map->occupiedCount()
    <<",\"inflated\":"<<map->inflatedCount()<<",\"observation_range_m\":"<<observation_range_<<",\"retention_s\":"<<map->config().retention_s
    <<",\"inflation_xy_m\":"<<map->config().inflation_xy
    <<",\"inflation_down_m\":"<<map->config().inflation_down
    <<",\"inflation_up_m\":"<<map->config().inflation_up
    <<",\"storage_min_z_m\":"<<map->config().minimum.z()
    <<",\"query_below_m\":"<<map->config().query_below
    <<",\"query_above_m\":"<<map->config().query_above<<",\"detail\":"<<std::quoted(detail_)<<"}";
  std_msgs::msg::String message;message.data=state.str();state_pub_->publish(message);
}
} // namespace ego_planner
