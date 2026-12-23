#include "SmplLiveKalmanFilter.h"
#include <chrono>
#include <iostream>
#include <stdexcept>

int main()
{
  mc_rtc::Configuration config;
  config.add("SSMPFL").add("HumanKalmanFilter").add("Enabled", true);
  SmplLiveKalmanFilter filter;
  filter.configure(config);
  SmplLiveInput live;
  live.enabled = live.havePose = live.valid = true;
  for(size_t i = 0; i < 24; ++i) live.pose[3+4*i] = 1.f;
  auto sample = [&](double x, double angle, double dt = 1./30., bool flip = false)
  {
    live.previousPose = live.pose;
    live.previousPeriod = dt;
    live.pose[0] = static_cast<float>(x);
    const double sign = flip ? -1. : 1.;
    live.pose[3] = static_cast<float>(sign * std::cos(angle/2.));
    live.pose[6] = static_cast<float>(sign * std::sin(angle/2.));
    live.received = SmplLiveInput::now();
    ++live.revision;
    filter.update(live);
  };
  auto check = [](bool condition, const char * message)
  {
    if(!condition) throw std::runtime_error(message);
  };
  for(int i = 0; i < 100; ++i) sample(0., 0., 1./30., i%2);
  check(filter.linear().norm() < 1e-9 && filter.angular(0).norm() < 1e-9, "Stationary/quaternion sign test failed");
  sample(.2, .5);
  std::cout << "20 cm spike estimated as " << filter.position().x() << " m, velocity " << filter.linear().norm() << " m/s\n";
  check(filter.position().x() > 0. && filter.position().x() < .12 && filter.linear().norm() < 1.5, "Spike attenuation failed");
  check(filter.rotation(0).angularDistance(Eigen::Quaterniond::Identity()) < .3, "Angular spike attenuation failed");
  auto before = filter.position();
  filter.update(live);
  check((before-filter.position()).norm() == 0., "Repeated sample updated filter");
  for(int i = 0; i < 60; ++i) sample(0., 0.);
  double t = 0.;
  const auto start = std::chrono::steady_clock::now();
  for(int i = 0; i < 120; ++i)
  {
    const double dt = i%2 ? 1./25. : 1./35.;
    t += dt; sample(t, 4.*t, dt, i%2);
    check(std::abs(filter.rotation(0).norm()-1.) < 1e-10, "Nonunit quaternion");
  }
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now()-start).count()/120;
  std::cout << "Sustained motion: " << filter.linear().norm() << " m/s, " << filter.angular(0).norm() << " rad/s; update " << us << " us\n";
  check(std::abs(filter.linear().norm()-1.) < .05 && std::abs(filter.angular(0).norm()-4.) < .2, "Sustained motion tracking failed");
  before = filter.position();
  live.valid = false; filter.update(live);
  check(!filter.velocityValid() && (before-filter.position()).norm() == 0., "Invalid tracking did not hold geometry");
  live.valid = true; sample(2., 0.);
  check(!filter.velocityValid() && std::abs(filter.position().x()-2.) < 1e-6, "Reacquisition failed");
  sample(2., 0.);
  check(filter.velocityValid(), "Reacquisition velocity failed");
  filter.update(live, true);
  check(!filter.velocityValid(), "Pause did not clear velocity validity");
}
