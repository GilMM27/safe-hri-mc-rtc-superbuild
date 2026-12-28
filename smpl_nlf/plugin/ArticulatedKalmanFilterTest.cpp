#include "ArticulatedKalmanFilter.h"

#include <iostream>

int main()
{
  smpl_nlf::ArticulatedKalmanFilter filter;
  mc_rtc::Configuration config;
  filter.configure(config);
  if(!filter.enabled()) throw std::runtime_error("The NLF filter should be enabled by default");

  const double dt = 1. / 30.;
  const auto orientation = [](double angle) {
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
  };
  const auto sample = [&](double x, double yaw, double joint, bool contiguous) {
    filter.update(Eigen::Vector3d(x, 0., 0.), orientation(yaw), {{"Head_1", joint}}, dt, contiguous);
  };
  sample(0., 0., 0., false);
  for(int i = 0; i < 100; ++i) sample(0., 0., 0., true);
  sample(.2, .5, .5, true);
  if(!(filter.position().x() > 0. && filter.position().x() < .12
       && filter.orientation().angularDistance(Eigen::Quaterniond::Identity()) < .3
       && filter.joints().at("Head_1") > 0. && filter.joints().at("Head_1") < .3))
    throw std::runtime_error("Pose spike was not attenuated");
  if(!filter.linear().allFinite() || !filter.angular().allFinite()
     || !std::isfinite(filter.jointRates().at("Head_1")))
    throw std::runtime_error("Invalid estimated rates");

  sample(0., 0., 0., false);
  for(int i = 1; i <= 120; ++i)
  {
    const double t = i * dt;
    sample(t, 4. * t, .05 * t, true);
  }
  if(std::abs(filter.linear().norm() - 1.) > .05 || std::abs(filter.angular().norm() - 4.) > .2
     || std::abs(filter.jointRates().at("Head_1") - .05) > .01)
    throw std::runtime_error("Sustained motion was not tracked");

  // After invalid input, timeout or a new session, the next accepted
  // measurement seeds the pose and clears all estimated rates.
  sample(2., -.4, .2, false);
  if((filter.position() - Eigen::Vector3d(2., 0., 0.)).norm() > 1e-12
     || filter.orientation().angularDistance(orientation(-.4)) > 1e-12
     || filter.joints().at("Head_1") != .2 || filter.linear().norm() != 0.
     || filter.angular().norm() != 0. || filter.jointRates().at("Head_1") != 0.)
    throw std::runtime_error("Filter did not reseed correctly");

  sample(2., -.4, .5, false);
  filter.limitJoint("Head_1", -.45, .45);
  if(filter.joints().at("Head_1") != .45) throw std::runtime_error("Joint limit was not applied");
  std::cout << "Articulated Kalman filter tests passed" << std::endl;
}
