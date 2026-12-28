#include "PoseSubscriber.h"
#include "ArticulatedKalmanFilter.h"

#include <mc_control/GlobalPlugin.h>
#include <mc_control/GlobalPluginMacros.h>
#include <mc_rtc/gui/Robot.h>

#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace
{
struct SMPLNLF : mc_control::GlobalPlugin
{
  GlobalPluginConfiguration configuration() override { return {true, false, true}; }

  void init(mc_control::MCGlobalController & controller, const mc_rtc::Configuration &) override
  {
    const char * topic = std::getenv("NLF_HUMAN_POSE_TOPIC");
    if(!topic || !*topic) { throw std::runtime_error("SMPLNLF requires NLF_HUMAN_POSE_TOPIC"); }
    subscriber_ = std::make_unique<smpl_nlf::PoseSubscriber>(topic);
    latest_ = subscriber_->latestPacket();
    reset(controller);
  }

  void reset(mc_control::MCGlobalController & controller) override
  {
    const auto safety = controller.controller().config()("SSMPFL");
    human_ = static_cast<std::string>(safety("HumanRobot"));
    maxAge_ = safety("MaxSampleAgeSeconds", 0.1);
    if(!std::isfinite(maxAge_) || maxAge_ <= 0) { throw std::invalid_argument("Invalid human tracking timeout"); }
    kalman_.configure(safety);
    pauseOnTrackingLoss_ = safety("PauseOnTrackingLoss", true);
    packet_.reset();
    acceptedAt_ = 0;
    haveSequence_ = havePrevious_ = acquired_ = velocityValid_ = false;
    controller.controller().gui()->removeElement({"MeasuredRobots"}, human_);
    auto & store = controller.controller().datastore();
    key_ = safety("TrackingStatusKey", "HumanTracking::" + human_);
    if(!store.has(key_)) { store.make<mc_rtc::Configuration>(key_); }
    publishStatus(store, now());
  }

  void before(mc_control::MCGlobalController & controller) override
  {
    auto & ctl = controller.controller();
    const auto time = now();
    const auto packet = latest_();
    if(packet && packet != packet_)
    {
      packet_ = packet;
      try
      {
        update(ctl, mc_rtc::Configuration::fromData(std::string(packet->begin(), packet->end())), time);
      }
      catch(const std::exception & error)
      {
        havePrevious_ = velocityValid_ = false;
        mc_rtc::log::warning("Invalid NLF tracking sample: {}", error.what());
      }
    }
    publishStatus(ctl.datastore(), time);
  }

  void after(mc_control::MCGlobalController &) override {}

private:
  static double now()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void publishStatus(mc_rtc::DataStore & store, double time) const
  {
    const double age = acquired_ ? std::max(0., time - acceptedAt_) : -1.;
    const bool fresh = acquired_ && age <= maxAge_;
    mc_rtc::Configuration status;
    status.add("acquired", acquired_);
    status.add("requiresFresh", acquired_ && pauseOnTrackingLoss_);
    status.add("fresh", fresh);
    status.add("age", age);
    status.add("velocityValid", fresh && velocityValid_);
    store.assign<mc_rtc::Configuration>(key_, status);
  }

  void update(mc_control::MCController & ctl, const mc_rtc::Configuration & sample, double time)
  {
    const auto session = static_cast<uint64_t>(sample("session"));
    const auto sequence = static_cast<uint64_t>(sample("sequence"));
    if(haveSequence_ && session == session_ && sequence <= sequence_) { return; }
    const bool sameSession = haveSequence_ && session == session_;
    haveSequence_ = true;
    session_ = session;
    sequence_ = sequence;
    const double source = sample("sourceTime");
    const double received = sample("receivedAt");
    const bool previousValid = havePrevious_;
    havePrevious_ = velocityValid_ = false;
    if(!static_cast<bool>(sample("valid")) || !std::isfinite(source) || !std::isfinite(received)
       || received <= 0 || received > time || time - received > maxAge_) { return; }
    if(sameSession && acquired_ && (received <= acceptedAt_ || source <= sourceTime_)) { return; }

    const Eigen::Vector3d position = sample("position");
    const Eigen::Vector4d coefficients = sample("orientation");
    Eigen::Quaterniond orientation(coefficients[0], coefficients[1], coefficients[2], coefficients[3]);
    if(!position.allFinite() || !coefficients.allFinite() || std::abs(orientation.norm() - 1.) > 1e-5)
    {
      throw std::invalid_argument("Invalid root pose");
    }
    orientation.normalize();
    const auto joints = static_cast<std::map<std::string, double>>(sample("joints"));
    auto & human = ctl.robots().robot(human_);
    for(const auto & [name, value] : joints)
    {
      if(human.mb().joint(human.jointIndexByName(name)).dof() != 1 || !std::isfinite(value))
      {
        throw std::invalid_argument("Invalid articulated joint: " + name);
      }
    }
    if(joints.empty() || (acquired_ && joints.size() != joints_.size()))
    {
      throw std::invalid_argument("Incomplete articulated pose");
    }

    const double dt = source - sourceTime_;
    velocityValid_ = sameSession && previousValid && dt > 0 && dt <= maxAge_
                     && received - acceptedAt_ <= maxAge_;
    if(acquired_)
    {
      for(const auto & [name, value] : joints)
      {
        if(!joints_.count(name)) { throw std::invalid_argument("Unexpected articulated joint: " + name); }
      }
    }

    Eigen::Vector3d filteredPosition = position;
    Eigen::Quaterniond filteredOrientation = orientation;
    Eigen::Vector3d angular = Eigen::Vector3d::Zero(), linear = Eigen::Vector3d::Zero();
    auto filteredJoints = joints;
    std::map<std::string, double> jointRates;
    if(kalman_.enabled())
    {
      kalman_.update(position, orientation, joints, dt, velocityValid_);
      for(const auto & [name, value] : joints)
      {
        const auto index = human.jointIndexByName(name);
        kalman_.limitJoint(name, human.ql()[index][0], human.qu()[index][0]);
      }
      filteredPosition = kalman_.position();
      filteredOrientation = kalman_.orientation();
      filteredJoints = kalman_.joints();
      if(velocityValid_)
      {
        angular = kalman_.angular();
        linear = kalman_.linear();
        jointRates = kalman_.jointRates();
      }
    }
    else if(velocityValid_)
    {
      const Eigen::AngleAxisd delta(previousOrientation_.conjugate() * orientation);
      angular = delta.axis() * delta.angle() / dt;
      linear = orientation.conjugate() * ((position - previousPosition_) / dt);
      for(const auto & [name, value] : joints) { jointRates.emplace(name, (value - joints_.at(name)) / dt); }
    }

    auto apply = [&](mc_rbdyn::Robot & robot)
    {
      for(auto & joint : robot.alpha()) { std::fill(joint.begin(), joint.end(), 0.); }
      robot.posW(sva::PTransformd(filteredOrientation.toRotationMatrix().transpose(), filteredPosition));
      if(velocityValid_)
      {
        std::copy_n(angular.data(), 3, robot.alpha()[0].begin());
        std::copy_n(linear.data(), 3, robot.alpha()[0].begin() + 3);
      }
      for(const auto & [name, value] : filteredJoints)
      {
        const auto index = robot.jointIndexByName(name);
        robot.q()[index][0] = value;
        if(velocityValid_) { robot.alpha()[index][0] = jointRates.at(name); }
      }
      robot.forwardKinematics();
      robot.forwardVelocity();
    };
    apply(human);
    apply(ctl.realRobots().robot(human_));
    if(!acquired_)
    {
      ctl.gui()->addElement({"MeasuredRobots"}, mc_rtc::gui::Robot(human_, [&ctl, name = human_]() -> const mc_rbdyn::Robot &
      {
        return ctl.realRobots().robot(name);
      }));
    }
    joints_ = joints;
    previousPosition_ = position;
    previousOrientation_ = orientation;
    sourceTime_ = source;
    acceptedAt_ = received;
    acquired_ = havePrevious_ = true;
  }

  smpl_nlf::ArticulatedKalmanFilter kalman_;
  std::unique_ptr<smpl_nlf::PoseSubscriber> subscriber_;
  smpl_nlf::LatestPacket latest_;
  smpl_nlf::Mailbox packet_;
  std::string human_, key_;
  std::map<std::string, double> joints_;
  Eigen::Vector3d previousPosition_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond previousOrientation_ = Eigen::Quaterniond::Identity();
  uint64_t session_ = 0, sequence_ = 0;
  double sourceTime_ = 0, acceptedAt_ = 0, maxAge_ = 0;
  bool pauseOnTrackingLoss_ = true;
  bool haveSequence_ = false, havePrevious_ = false, acquired_ = false, velocityValid_ = false;
};
}

EXPORT_MC_RTC_PLUGIN("SMPLNLF", SMPLNLF)
