#include "PoseSubscriber.h"

#include <mc_control/GlobalPlugin.h>
#include <mc_control/GlobalPluginMacros.h>

#include <cstdlib>
#include <stdexcept>

namespace
{
struct SMPLNLF : mc_control::GlobalPlugin
{
  GlobalPluginConfiguration configuration() override { return {false, false, false}; }

  void init(mc_control::MCGlobalController & controller, const mc_rtc::Configuration &) override
  {
    const char * topic = std::getenv("SMPL_NLF_ROS_TOPIC");
    if(!topic || !*topic)
    {
      throw std::runtime_error("SMPLNLF requires SMPL_NLF_ROS_TOPIC");
    }
    subscriber_ = std::make_unique<smpl_nlf::PoseSubscriber>(topic);
    reset(controller);
  }

  void reset(mc_control::MCGlobalController & controller) override
  {
    auto & store = controller.controller().datastore();
    using smpl_nlf::LatestPacket;
    using smpl_nlf::datastoreKey;
    if(!store.has(datastoreKey)) { store.make<LatestPacket>(datastoreKey); }
    store.assign<LatestPacket>(datastoreKey, subscriber_->latestPacket());
  }

  void before(mc_control::MCGlobalController &) override {}
  void after(mc_control::MCGlobalController &) override {}

private:
  std::unique_ptr<smpl_nlf::PoseSubscriber> subscriber_;
};
}

EXPORT_MC_RTC_PLUGIN("SMPLNLF", SMPLNLF)
