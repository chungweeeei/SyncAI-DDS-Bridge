#ifndef SYNCAI_DDS_BRIDGE__DDS_BRIDGE_HPP_
#define SYNCAI_DDS_BRIDGE__DDS_BRIDGE_HPP_

// The whitelist bridge between a robot's own DDS domain, which never leaves
// loopback, and the fleet's, which the robots share over one network
// interface. The messages are carried by CycloneDDS's own API, one
// participant in each domain, as bytes (opaque_type.hpp) under the names ROS
// gives them on DDS, so `ros2 topic echo` reads what the bridge writes.
// rclcpp is here for the parameters, the log and the timers. README.md has the
// design; links.hpp the whitelist and the two domains' configuration.
//
// A robot's own messages only go out, and what comes in is never sent back:
//   1. the fleet-side reader ignores this participant's writers;
//   2. what comes in is published on a local topic no link reads
//      (parseLinks() refuses a whitelist where one would);
//   3. the reader of a carried topic drops what carries its own robot_id.

#include <atomic>
#include <cstdint>
#include <deque>
#include <string>
#include <thread>
#include <vector>

#include "dds/dds.h"
#include "rclcpp/rclcpp.hpp"
#include "syncai_dds_bridge/links.hpp"

namespace syncai_dds_bridge
{

// One direction of one link: what `from` takes is written to `to`.
struct Forward
{
  dds_entity_t from = 0, to = 0;
  std::atomic<uint64_t> count{0};  // since the last status line
};

struct Qos;

class DdsBridge : public rclcpp::Node
{
public:
  DdsBridge();
  ~DdsBridge() override;

  // Reads the parameters, joins the robot's domain and starts carrying, or
  // opening the fleet's domain until it can. False after a fatal log line.
  bool start();

private:
  bool readParameters();
  bool joinRobotDomain();
  void openFleet();
  void closeFleet(const std::string & what, dds_return_t rc);
  void retryFleet();
  dds_entity_t createWriter(
    dds_entity_t participant, const std::string & ros_topic, const Link & link, const Qos & qos);
  dds_entity_t createReader(
    dds_entity_t participant, const std::string & ros_topic, const Link & link, const Qos & qos,
    Forward & f);
  static dds_entity_t createTopic(
    dds_entity_t participant, const std::string & ros_topic, const Link & link);
  void carry();
  static void forward(Forward & f);
  void logStatus();

  // Parameters.
  int fleet_domain_ = 42;
  size_t local_domain_ = 0;
  std::string interface_, fleet_config_;
  std::vector<std::string> peers_;
  std::vector<Link> links_;

  // Why the fleet's side is not up, for the status line; empty once it is.
  std::string down_;

  // Per link, out (robot -> fleet) and in (fleet -> robot). A deque: the
  // waitset holds pointers to its elements.
  std::deque<Forward> out_, in_;

  dds_entity_t local_ = 0;                // the bridge's participant on the robot's domain
  dds_entity_t fleet_ = 0;                // the fleet's domain; deleting it deletes all in it
  std::vector<dds_entity_t> from_robot_;  // readers on local_, made with the fleet's side
  dds_entity_t waitset_ = 0, wake_ = 0;
  std::atomic<bool> stopping_{false};
  std::thread carrier_;

  rclcpp::TimerBase::SharedPtr retry_, status_;
};

}  // namespace syncai_dds_bridge

#endif  // SYNCAI_DDS_BRIDGE__DDS_BRIDGE_HPP_
