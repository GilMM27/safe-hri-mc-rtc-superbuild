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
    live.sourceTime += dt;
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
  // The transport can accept samples faster than the estimator consumes them.
  // A skipped packet must not shorten the prediction interval.
  filter.reset();
  sample(0., 0.);
  SmplLiveKalmanFilter reference = filter;
  SmplLiveInput referenceLive = live;
  const double dt = 1./30.;
  live.sourceTime += dt;
  ++live.revision;
  live.pose[0] = .05f;
  sample(.1, .2, dt);
  referenceLive.sourceTime = live.sourceTime;
  referenceLive.received = SmplLiveInput::now();
  referenceLive.previousPeriod = 2.*dt;
  referenceLive.pose = live.pose;
  referenceLive.revision = live.revision;
  reference.update(referenceLive);
  check((filter.position()-reference.position()).norm() < 1e-10, "Skipped sample changed position prediction");
  check((filter.linear()-reference.linear()).norm() < 1e-10, "Skipped sample changed velocity prediction");
  check(filter.rotation(0).angularDistance(reference.rotation(0)) < 1e-10, "Skipped sample changed rotation prediction");

  // An invalid packet may have been accepted and superseded before update().
  ++live.continuity;
  sample(3., .4);
  check(!filter.velocityValid() && std::abs(filter.position().x()-3.) < 1e-6, "Hidden tracking loss did not reseed");
  ++live.session;
  sample(4., .5);
  check(!filter.velocityValid() && std::abs(filter.position().x()-4.) < 1e-6, "Session restart did not reseed");

  // Exercise changing rotation axes in a non-root joint.
  filter.reset();
  Eigen::Quaterniond orientation(Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitY()));
  Eigen::Vector3d omega;
  for(int k = 0; k < 300; ++k)
  {
    const double time = k*dt;
    omega = Eigen::Vector3d(std::cos(time), std::sin(time), .4);
    orientation = Eigen::Quaterniond(Eigen::AngleAxisd(dt*omega.norm(), omega.normalized())) * orientation;
    live.previousPose = live.pose;
    live.pose[7] = static_cast<float>(orientation.w());
    live.pose[8] = static_cast<float>(orientation.x());
    live.pose[9] = static_cast<float>(orientation.y());
    live.pose[10] = static_cast<float>(orientation.z());
    live.previousPeriod = dt;
    live.sourceTime += dt;
    live.received = SmplLiveInput::now();
    ++live.revision;
    filter.update(live);
    if(k > 30)
    {
      check(filter.rotation(1).angularDistance(orientation) < .04, "Multi-axis orientation tracking failed");
      check((filter.angular(1)-orientation.conjugate()*omega).norm() < .25, "Multi-axis angular rate tracking failed");
    }
  }
}
