#include <mc_control/GlobalPlugin.h>
#include <mc_control/GlobalPluginMacros.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <atomic>
#include <cstdlib>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace
{
using Packet = std::vector<uint8_t>;
using LatestPacket = std::function<std::shared_ptr<const Packet>()>;
constexpr auto datastoreKey = "SMPLNLF::LatestPacket";
constexpr size_t packetSize = 112 + (99 + 6890 * 3) * sizeof(float);

struct SMPLNLF : mc_control::GlobalPlugin
{
  ~SMPLNLF() override
  {
    stop_ = true;
    if(worker_.joinable()) { worker_.join(); }
  }

  GlobalPluginConfiguration configuration() override { return {false, false, false}; }

  void init(mc_control::MCGlobalController & controller, const mc_rtc::Configuration &) override
  {
    const char * topic = std::getenv("SMPL_NLF_ROS_TOPIC");
    if(!topic || !*topic) { return; }

    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("smpl_nlf_ingest",
        rclcpp::NodeOptions().context(context_).enable_rosout(false));
    subscription_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [mailbox = mailbox_](std_msgs::msg::UInt8MultiArray::ConstSharedPtr message) {
          if(message->data.size() == packetSize)
          {
            auto packet = std::shared_ptr<const Packet>(message, &message->data);
            std::atomic_store(mailbox.get(), std::move(packet));
          }
        });

    rclcpp::ExecutorOptions options;
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    reset(controller);
    worker_ = std::thread([this] {
      while(!stop_ && context_->is_valid()) { executor_->spin_once(std::chrono::milliseconds(20)); }
    });
  }

  void reset(mc_control::MCGlobalController & controller) override
  {
    if(!subscription_) { return; }
    auto & store = controller.controller().datastore();
    if(!store.has(datastoreKey)) { store.make<LatestPacket>(datastoreKey); }
    store.assign<LatestPacket>(datastoreKey, [mailbox = mailbox_] { return std::atomic_load(mailbox.get()); });
  }

  void before(mc_control::MCGlobalController &) override {}
  void after(mc_control::MCGlobalController &) override {}

private:
  std::shared_ptr<std::shared_ptr<const Packet>> mailbox_ = std::make_shared<std::shared_ptr<const Packet>>();
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
};
}

EXPORT_MC_RTC_PLUGIN("SMPLNLF", SMPLNLF)
