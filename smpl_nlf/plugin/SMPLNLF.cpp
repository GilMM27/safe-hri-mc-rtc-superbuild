#include "PoseSubscriber.h"

#include <mc_control/GlobalPlugin.h>
#include <mc_control/GlobalPluginMacros.h>
#include <mc_mujoco/SmplLiveInput.h>
#include <mc_mujoco/SmplLiveEstimate.h>
#include "SmplLiveKalmanFilter.h"

#include <cstdlib>
#include <filesystem>
#include <stdexcept>

namespace
{
struct SMPLNLF : mc_control::GlobalPlugin
{
  GlobalPluginConfiguration configuration() override { return {hardware_, false, false}; }

  void init(mc_control::MCGlobalController & controller, const mc_rtc::Configuration &) override
  {
    const char * topic = std::getenv("SMPL_NLF_ROS_TOPIC");
    if(!topic || !*topic)
    {
      throw std::runtime_error("SMPLNLF requires SMPL_NLF_ROS_TOPIC");
    }
    subscriber_ = std::make_unique<smpl_nlf::PoseSubscriber>(topic);
    latest_ = subscriber_->latestPacket();
    if(hardware_)
    {
      const char * cache = std::getenv("SMPLH_CACHE");
      if(!cache) { throw std::runtime_error("Hardware SMPLNLF requires SMPLH_CACHE"); }
      auto path = std::filesystem::path(cache);
      if(path.filename() != "smplh_cache.bin") { path /= "smplh_cache.bin"; }
      live_.configure(path.string(), true);
    }
    reset(controller);
  }

  void reset(mc_control::MCGlobalController & controller) override
  {
    auto & store = controller.controller().datastore();
    using smpl_nlf::LatestPacket;
    using smpl_nlf::datastoreKey;
    if(!store.has(datastoreKey)) { store.make<LatestPacket>(datastoreKey); }
    store.assign<LatestPacket>(datastoreKey, latest_);
    kalman_.configure(controller.controller().config());
    if(!hardware_)
    {
      simulationLogger_ = &controller.controller().logger();
      simulationLogsRegistered_ = false;
      EstimateSmplLivePose estimate;
      if(kalman_.enabled())
      {
        estimate = [this](const SmplLiveInput & live, bool paused) { return estimatePose(live, paused); };
      }
      if(!store.has(smplLiveEstimateKey)) { store.make<EstimateSmplLivePose>(smplLiveEstimateKey); }
      store.assign<EstimateSmplLivePose>(smplLiveEstimateKey, std::move(estimate));
    }
    if(hardware_)
    {
      const auto safety = controller.controller().config()("SSMPFL");
      human_ = static_cast<std::string>(safety("HumanRobot"));
      maxSampleAge_ = safety("MaxSampleAgeSeconds", 0.1);
      kalman_.addLogEntries(controller.controller().logger(), live_);
      updateHuman(controller);
    }
  }

  void before(mc_control::MCGlobalController & controller) override { if(hardware_) { updateHuman(controller); } }
  void after(mc_control::MCGlobalController &) override {}

private:
  SmplLiveEstimate estimatePose(const SmplLiveInput & live, bool paused)
  {
    if(!simulationLogsRegistered_)
    {
      simulationLogsRegistered_ = true;
      kalman_.addLogEntries(*simulationLogger_, live);
    }
    kalman_.update(live, paused);
    SmplLiveEstimate estimate;
    estimate.havePose = kalman_.haveEstimate();
    estimate.velocityValid = kalman_.velocityValid();
    if(!estimate.havePose) return estimate;
    const auto & position = kalman_.position();
    std::copy_n(position.data(), 3, estimate.pose.begin());
    for(size_t i = 0; i < 24; ++i)
    {
      const auto & orientation = kalman_.rotation(i);
      auto * q = estimate.pose.data() + 3 + 4*i;
      q[0] = orientation.w();
      std::copy_n(orientation.vec().data(), 3, q + 1);
      if(estimate.velocityValid)
      {
        const auto angular = kalman_.angular(i);
        std::copy_n(angular.data(), 3, estimate.angular[i].begin());
      }
    }
    if(estimate.velocityValid)
    {
      const auto linear = kalman_.linear();
      std::copy_n(linear.data(), 3, estimate.linear.begin());
    }
    return estimate;
  }

  void updateHuman(mc_control::MCGlobalController & controller)
  {
    auto & ctl = controller.controller();
    live_.poll(latest_());
    const double age = live_.poseReceived > 0. ? SmplLiveInput::now() - live_.poseReceived : -1.;
    // Invalid packets leave the last valid pose in live_.pose. Its age, rather
    // than the latest packet's validity, determines whether it is usable.
    const bool fresh = live_.havePose && age >= 0. && age <= maxSampleAge_;
    kalman_.update(live_);
    const bool filtered = kalman_.enabled() && kalman_.haveEstimate();
    const bool velocityValid = kalman_.enabled() ? kalman_.velocityValid()
        : live_.fresh() && live_.previousPose.size() == 99 && live_.previousPeriod > 0.;
    if(live_.havePose)
    {
      auto apply = [&](mc_rbdyn::Robot & human)
      {
        for(size_t i = 0; i < 24; ++i)
        {
          const size_t joint = i == 0 ? 0 : human.jointIndexByName("smplh_joint_" + std::to_string(i));
          const float * q = live_.pose.data() + 3 + 4 * i;
          auto & alpha = human.alpha()[joint];
          std::fill(alpha.begin(), alpha.end(), 0.);
          if(i == 0) { human.q()[joint] = {q[0], q[1], q[2], q[3], live_.pose[0], live_.pose[1], live_.pose[2]}; }
          else { human.q()[joint].assign(q, q + 4); }
          if(filtered)
          {
            const auto & orientation = kalman_.rotation(i);
            human.q()[joint] = {orientation.w(), orientation.x(), orientation.y(), orientation.z()};
            if(i == 0)
            {
              const auto & position = kalman_.position();
              human.q()[joint].insert(human.q()[joint].end(), {position.x(), position.y(), position.z()});
            }
            if(velocityValid)
            {
              const auto angular = kalman_.angular(i);
              std::copy(angular.data(), angular.data()+3, alpha.begin());
              if(i == 0)
              {
                const auto linear = kalman_.linear();
                std::copy(linear.data(), linear.data()+3, alpha.begin()+3);
              }
            }
          }
          else if(velocityValid)
          {
            const float * previous = live_.previousPose.data() + 3 + 4 * i;
            const Eigen::Quaterniond a(previous[0], previous[1], previous[2], previous[3]);
            const Eigen::Quaterniond b(q[0], q[1], q[2], q[3]);
            const Eigen::AngleAxisd delta(a.conjugate() * b);
            const Eigen::Vector3d angular = delta.axis() * delta.angle() / live_.previousPeriod;
            for(int axis = 0; axis < 3; ++axis) { alpha[axis] = angular[axis]; }
            if(i == 0)
            {
              const Eigen::Vector3d linear = b.conjugate()
                  * ((Eigen::Map<const Eigen::Vector3f>(live_.pose.data())
                      - Eigen::Map<const Eigen::Vector3f>(live_.previousPose.data())).cast<double>()
                     / live_.previousPeriod).eval();
              for(int axis = 0; axis < 3; ++axis) { alpha[3 + axis] = linear[axis]; }
            }
          }
        }
        human.forwardKinematics();
        human.forwardVelocity();
      };
      apply(ctl.robots().robot(human_));
      apply(ctl.realRobots().robot(human_));
    }
    mc_rtc::Configuration status;
    status.add("acquired", live_.havePose);
    status.add("fresh", fresh);
    status.add("held", live_.havePose && !live_.fresh());
    status.add("velocityValid", velocityValid);
    status.add("session", live_.session);
    status.add("sequence", live_.sequence);
    status.add("age", age);
    // Before the first fitted pose, use the controller's no-human behavior.
    // After acquisition, an expired pose requires a command hold.
    status.add("requiresFresh", live_.havePose);
    const auto key = "SMPLHTracking::" + human_;
    auto & store = ctl.datastore();
    if(!store.has(key)) { store.make<mc_rtc::Configuration>(key); }
    store.assign<mc_rtc::Configuration>(key, status);
  }

  const bool hardware_ = std::getenv("SMPL_NLF_HARDWARE") != nullptr;
  SmplLiveInput live_;
  SmplLiveKalmanFilter kalman_;
  mc_rtc::Logger * simulationLogger_ = nullptr;
  bool simulationLogsRegistered_ = false;
  double maxSampleAge_ = 0.1;
  std::string human_;
  smpl_nlf::LatestPacket latest_;
  std::unique_ptr<smpl_nlf::PoseSubscriber> subscriber_;
};
}

EXPORT_MC_RTC_PLUGIN("SMPLNLF", SMPLNLF)
