#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace smpl_nlf
{
using Packet = std::vector<uint8_t>;
using Mailbox = std::shared_ptr<const Packet>;
using LatestPacket = std::function<Mailbox()>;
constexpr auto datastoreKey = "SMPLNLF::LatestPacket";
constexpr size_t packetSize = 112 + (99 + 6890 * 3) * sizeof(float);

class PoseSubscriber
{
public:
  explicit PoseSubscriber(const std::string & topic)
  {
    context_->init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>(
        "smpl_nlf_ingest", rclcpp::NodeOptions().context(context_).enable_rosout(false));
    subscription_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [mailbox = mailbox_](std_msgs::msg::UInt8MultiArray::ConstSharedPtr message) {
          if(message->data.size() == packetSize)
          {
            auto packet = Mailbox(message, &message->data);
            std::atomic_store(mailbox.get(), std::move(packet));
          }
        });
    rclcpp::ExecutorOptions options;
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    worker_ = std::thread([this] {
      while(!stop_ && context_->is_valid())
      {
        executor_->spin_once(std::chrono::milliseconds(20));
      }
    });
  }

  ~PoseSubscriber()
  {
    stop_ = true;
    if(worker_.joinable()) { worker_.join(); }
    context_->shutdown("SMPL subscriber closed");
  }

  LatestPacket latestPacket() const
  {
    return [mailbox = mailbox_] { return std::atomic_load(mailbox.get()); };
  }

private:
  std::shared_ptr<Mailbox> mailbox_ = std::make_shared<Mailbox>();
  rclcpp::Context::SharedPtr context_ = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
};
}
