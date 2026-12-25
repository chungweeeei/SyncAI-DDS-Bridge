// The process of the bridge (dds_bridge.hpp): the middleware is chosen and
// configured here, before rclcpp loads it.

#include <cstdlib>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "syncai_dds_bridge/dds_bridge.hpp"
#include "syncai_dds_bridge/links.hpp"

int main(int argc, char ** argv)
{
  // Before the middleware is loaded. The robot's domain is made by
  // rmw_cyclonedds (the launch picks it) from CYCLONEDDS_URI, and the bridge's
  // own participant joins it; the container's value is the stack's file, on a
  // Fast DDS robot not even CycloneDDS's. ROS_LOCALHOST_ONLY would drop the
  // stack's non-loopback addresses. The fleet's domain is made in openFleet()
  // with its configuration handed over directly.
  setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp", 1);
  const char * stack_addresses = std::getenv("SYNCAI_DDS_BRIDGE_STACK_ADDRESSES");
  setenv(
    "CYCLONEDDS_URI",
    syncai_dds_bridge::localDomainConfig(
      syncai_dds_bridge::splitList(stack_addresses ? stack_addresses : ""))
      .c_str(),
    1);
  unsetenv("ROS_LOCALHOST_ONLY");

  rclcpp::init(argc, argv);
  auto bridge = std::make_shared<syncai_dds_bridge::DdsBridge>();
  const bool started = bridge->start();
  if (started) {
    rclcpp::spin(bridge);
  }
  bridge.reset();  // DDS entities before rclcpp's context
  rclcpp::shutdown();
  return started ? 0 : 1;
}
