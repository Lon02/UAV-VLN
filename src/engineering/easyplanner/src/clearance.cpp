#include <ego_planner/free_space.h>

double PlanningEnvironment::clearanceCost(const Eigen::Vector3d &p,Eigen::Vector3d *gradient) const {
  if(gradient) gradient->setZero();
  if(preferred_clearance<=0.) return 0.;
  double cost=0.;
  auto add=[&](double distance,const Eigen::Vector3d &direction) {
    const double deficit=std::max(0.,1.-distance/preferred_clearance);
    cost+=quadratic_clearance ? deficit*deficit : deficit*deficit*deficit;
    if(gradient) *gradient-=(quadratic_clearance ? 2.*deficit : 3.*deficit*deficit)/preferred_clearance*direction;
  };
  if(map) {const auto d=map->clearanceXY(p,preferred_clearance);add(d.first,d.second);}
  if(fence) {
    // Each rectangle face has an analytic signed distance. Summing faces also
    // gives a well-defined inward gradient in corners and narrow passages.
    for(int axis=0;axis<2;++axis) {
      const Eigen::Vector3d unit=Eigen::Vector3d::Unit(axis);
      add(p[axis]-fence->minimum()[axis],unit);
      add(fence->maximum()[axis]-p[axis],-unit);
    }
  }
  return cost;
}

double PlanningEnvironment::curveClearanceCost(const Eigen::MatrixXd &q,Eigen::MatrixXd &gradient) const {
  gradient=Eigen::MatrixXd::Zero(3,q.cols());
  if(preferred_clearance<=0. || clearance_weight==0.) return 0.;
  if(q.rows()!=3 || q.cols()<4) throw std::invalid_argument("Invalid clearance curve");
  // Three-point Gauss quadrature on the ACTUAL cubic, not its control polygon.
  // Normalize by spans: uniform retiming must not change geometric preference.
  // This is an objective approximation; continuous hard admission stays separate.
  constexpr double nodes[]={.1127016653792583,.5,.8872983346207417};
  constexpr double weights[]={5./18.,8./18.,5./18.};
  double cost=0.;const int spans=q.cols()-3;
  for(int i=0;i<spans;++i) for(int k=0;k<3;++k) {
    const double u=nodes[k],v=1.-u;
    const Eigen::Vector4d basis(v*v*v/6.,(3*u*u*u-6*u*u+4)/6.,
                               (-3*u*u*u+3*u*u+3*u+1)/6.,u*u*u/6.);
    Eigen::Vector3d g;
    const double w=weights[k]/spans;
    cost+=w*clearanceCost(q.middleCols(i,4)*basis,&g);
    gradient.middleCols(i,4)+=w*g*basis.transpose();
  }
  return cost;
}
