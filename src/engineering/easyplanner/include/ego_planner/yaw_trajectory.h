/****************************************************************************
 *
 *   Copyright (c) 2018-2019 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

// Duration equations adapted from PX4 v1.16.2 VelocitySmoothing and the
// HeadingSmoothing mapping: velocity -> heading, acceleration -> heading rate,
// jerk -> heading acceleration. Double precision; event-driven whole schedules
// preserve our existing atomic message and future-activation contract.
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ego_planner {
inline double wrapYaw(double x) { return std::atan2(std::sin(x),std::cos(x)); }
struct YawState { double position{0.},rate{0.},acceleration{0.}; };
// Acceleration-limited shortest-angle motion from the existing heading/rate.
// A new target does not force a stop unless its direction/distance requires it.
class YawTrajectory {
 public:
  std::vector<double> times,positions,rates;
  static YawTrajectory hold(double yaw) { return {{0.},{yaw},{0.}}; }
  double duration() const { return times.back(); }
  YawState at(double t) const {
    t=std::max(0.,t);
    if(t>=duration()) return {positions.back(),0.,0.};
    size_t i=std::upper_bound(times.begin(),times.end(),t)-times.begin()-1;
    double dt=t-times[i],a=(rates[i+1]-rates[i])/(times[i+1]-times[i]);
    return {positions[i]+rates[i]*dt+.5*a*dt*dt,rates[i]+a*dt,a};
  }
  YawTrajectory tail(double t) const {
    t=std::max(0.,t);auto s=at(t);
    YawTrajectory out{{0.},{s.position},{s.rate}};
    for(size_t i=0;i<times.size();++i) if(times[i]>t+1e-9) {
      out.times.push_back(times[i]-t);out.positions.push_back(positions[i]);out.rates.push_back(rates[i]);
    }
    return out;
  }
  void validate(double max_rate,double max_acc) const {
    if(times.empty() || times.size()!=positions.size() || times.size()!=rates.size() ||
       times[0]!=0. || std::abs(rates.back())>1e-8) throw std::invalid_argument("Invalid yaw schedule");
    for(size_t i=0;i<times.size();++i) {
      if(!std::isfinite(times[i]) || !std::isfinite(positions[i]) || !std::isfinite(rates[i]) ||
         std::abs(rates[i])>max_rate+1e-7) throw std::invalid_argument("Invalid yaw rate/number");
      if(i) {
        double dt=times[i]-times[i-1];
        if(dt<=0. || std::abs(rates[i]-rates[i-1])>max_acc*dt+1e-7 ||
           std::abs(positions[i]-positions[i-1]-.5*(rates[i]+rates[i-1])*dt)>1e-7)
          throw std::invalid_argument("Discontinuous or excessive yaw acceleration");
      }
    }
  }
  static YawTrajectory turn(YawState start,double target,double max_rate,double max_acc) {
    if(!std::isfinite(start.position) || !std::isfinite(start.rate) || !std::isfinite(target) ||
       !(max_rate>0.) || !(max_acc>0.) || std::abs(start.rate)>max_rate+1e-7)
      throw std::invalid_argument("Invalid turn boundary/limits");
    YawTrajectory out{{0.},{start.position},{start.rate}};
    target=start.position+wrapYaw(target-start.position);
    // PX4 computeDirection(): choose acceleration relative to the point at
    // which the CURRENT rate could reach zero. This handles close targets and
    // reversals without inserting an unnecessary stop for same-direction goals.
    const double stop=start.position+start.rate*std::abs(start.rate)/(2.*max_acc);
    const auto sign=[](double x) {return (x>0.)-(x<0.);};
    int direction=sign(target-stop);
    if(!direction) direction=sign(start.rate);
    if(direction) {
      const double acceleration=direction*max_acc,delta=target-start.position;
      const double discriminant=2.*start.rate*start.rate+4.*acceleration*delta;
      if(discriminant < -1e-10) throw std::runtime_error("Invalid heading duration discriminant");
      const double root=.5*std::sqrt(std::max(0.,discriminant));
      const double plus=(-start.rate+root)/acceleration;
      const double minus=(-start.rate-root)/acceleration;
      double t1=0.;
      if(plus>=0. && start.rate/acceleration+plus>=0.) t1=plus;
      else if(minus>=0. && start.rate/acceleration+minus>=0.) t1=minus;
      // PX4 saturateT1ForAccel(), expressed in angular units.
      const double peak=start.rate+acceleration*t1;
      if(peak>max_rate) t1=(max_rate-start.rate)/acceleration;
      else if(peak < -max_rate) t1=(-max_rate-start.rate)/acceleration;
      t1=std::max(0.,t1);
      const double t3=std::max(0.,t1+start.rate/acceleration);
      const double cruise_rate=start.rate+acceleration*t1;
      double t2=0.;
      if(std::abs(cruise_rate)>1e-12)
        t2=std::max(0.,(-.5*t1*t1*acceleration-t1*t3*acceleration-t1*start.rate+
                         .5*t3*t3*acceleration-t3*start.rate+delta)/cruise_rate);
      if(t1>1e-12) out.append(t1,cruise_rate);
      if(t2>1e-12) out.append(t2,cruise_rate);
      if(t3>1e-12) out.append(t3,0.);
    }
    if(std::abs(out.positions.back()-target)>1e-7)
      throw std::runtime_error("Heading schedule did not reach its target");
    out.validate(max_rate,max_acc);return out;
  }
  static YawTrajectory stop(YawState start,double max_rate,double max_acc) {
    if(!std::isfinite(max_acc) || max_acc<=0.) throw std::invalid_argument("Invalid heading stopping acceleration");
    // The same bounded profile, ending exactly where the current angular
    // momentum reaches zero. A cancelled MOVE must not retain its future yaw.
    return turn(start,start.position+start.rate*std::abs(start.rate)/(2.*max_acc),max_rate,max_acc);
  }
 private:
  void append(double dt,double rate) {
    positions.push_back(positions.back()+.5*(rates.back()+rate)*dt);
    times.push_back(times.back()+dt);rates.push_back(rate);
  }
};
} // namespace ego_planner
