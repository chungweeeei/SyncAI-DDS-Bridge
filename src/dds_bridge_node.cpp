// The whitelist bridge between a robot's own DDS domain, which never leaves
// loopback, and the fleet's, which the robots share over one network
// interface. One process, one participant in each domain. README.md has the
// design; links.hpp the whitelist and the two domains' configuration.
//
// A robot's own messages only go out, and what comes in is never sent back:
//   1. the fleet-side subscription ignores this participant's publications;
//   2. what comes in is published on a local topic no link reads
//      (parseLinks() refuses a whitelist where one would);
//   3. the reader of a carried topic drops what carries its own robot_id.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "syncai_dds_bridge/links.hpp"

namespace
{

using syncai_dds_bridge::Link;
using Bytes = std::shared_ptr<rclcpp::SerializedMessage>;

// Messages carried over one link since the last status line.
struct Carried
{
  std::atomic<uint64_t> out{0}, in{0};
};

// Everything on the fleet's domain.
struct FleetSide
{
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::GenericPublisher::SharedPtr> publishers;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions;
  std::thread spinner;
};

std::string joined(const std::vector<std::string> & list)
{
  std::string out;
  for (const std::string & s : list) {
    out += (out.empty() ? "" : ", ") + s;
  }
  return out.empty() ? "none" : out;
}

}  // namespace

int main(int argc, char ** argv)
{
  // Before the middleware is loaded. CycloneDDS on every robot, whatever the
  // stack runs on, so the fleet's domain is one DDS and each domain here
  // gets its own interface: rmw_cyclonedds reads CYCLONEDDS_URI when a
  // domain's first participant is made, so the variable is set once for the
  // robot's own domain now and once for the fleet's below. The container's
  // own value is the stack's file, which on a Fast DDS robot is not even
  // CycloneDDS's. ROS_LOCALHOST_ONLY would pin the fleet's domain to
  // loopback too.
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
  const auto node = std::make_shared<rclcpp::Node>("dds_bridge");
  const rclcpp::Logger logger = node->get_logger();

  const int fleet_domain =
    static_cast<int>(node->declare_parameter<int64_t>("fleet_domain_id", 42));
  const std::string interface = node->declare_parameter<std::string>("interface", "");
  const std::vector<std::string> peers =
    syncai_dds_bridge::splitList(node->declare_parameter<std::string>("peers", ""));
  const std::vector<std::string> lines =
    node->declare_parameter<std::vector<std::string>>("links", std::vector<std::string>{});

  const std::string ns = node->get_namespace();
  const size_t local_domain = rclcpp::contexts::get_global_default_context()->get_domain_id();
  std::vector<Link> links;
  std::string error, fleet_config;
  if (!syncai_dds_bridge::parseLinks(lines, ns, links, error)) {
    RCLCPP_FATAL(
      logger, "[dds_bridge] %s. Nothing is carried; fix `links` and restart", error.c_str());
    rclcpp::shutdown();
    return 1;
  }
  if (fleet_domain < 0 || fleet_domain > 232 || static_cast<size_t>(fleet_domain) == local_domain) {
    RCLCPP_FATAL(
      logger,
      "[dds_bridge] fleet_domain_id %d must be a DDS domain (0..232) other than this robot's own "
      "(%zu, ROS_DOMAIN_ID): on its own domain the robot's topics would leave it unfiltered",
      fleet_domain, local_domain);
    rclcpp::shutdown();
    return 1;
  }
  // Why the fleet's side is not up, for the status line; empty once it is.
  std::string down;
  if (links.empty()) {
    down = "`links` is empty";
  } else if (interface.empty()) {
    down = "`interface` is not set (the network interface the robots reach each other on)";
  } else if (!syncai_dds_bridge::fleetDomainConfig(interface, peers, fleet_config, error)) {
    RCLCPP_FATAL(logger, "[dds_bridge] %s. Nothing is carried; fix it and restart", error.c_str());
    rclcpp::shutdown();
    return 1;
  }
  const bool configured = down.empty();
  RCLCPP_INFO(
    logger,
    "[dds_bridge] robot domain %zu (loopback) <-> fleet domain %d on interface '%s', peers: %s; "
    "%zu links%s%s",
    local_domain, fleet_domain, interface.c_str(), joined(peers).c_str(), links.size(),
    configured ? "" : " -- not started: ", down.c_str());
  if (configured && peers.empty()) {
    RCLCPP_WARN(
      logger,
      "[dds_bridge] `peers` is empty and multicast is off: this bridge finds no other robot by "
      "itself, and is heard only by those that list this robot's address");
  }

  // The robot's side of what comes in: reliable, so a reader of either kind
  // matches it.
  std::deque<Carried> carried(links.size());
  std::vector<rclcpp::GenericPublisher::SharedPtr> local_publishers;
  for (const Link & link : links) {
    local_publishers.push_back(
      node->create_generic_publisher(link.local_in, link.type, rclcpp::QoS(10)));
    RCLCPP_INFO(
      logger, "[dds_bridge] link: %s -> fleet %s -> %s on the other robots (%s)",
      link.local_out.c_str(), link.fleet.c_str(), link.local_in.c_str(), link.type.c_str());
  }

  // The fleet's side, made when its interface is there: with none (Wi-Fi not
  // up yet, a robot on the bench) the domain cannot be created, and the
  // bridge keeps trying rather than leave a robot that joins the network
  // later deaf for good.
  FleetSide fleet;
  std::vector<rclcpp::GenericSubscription::SharedPtr> local_subscriptions;
  const auto open_fleet = [&]() {
    setenv("CYCLONEDDS_URI", fleet_config.c_str(), 1);
    const auto context = std::make_shared<rclcpp::Context>();
    try {
      rclcpp::InitOptions init;
      init.auto_initialize_logging(false);
      init.set_domain_id(static_cast<size_t>(fleet_domain));
      context->init(0, nullptr, init);
      // Nothing of ROS's own on the fleet's domain: no parameter services,
      // no rosout, only the links.
      rclcpp::NodeOptions options;
      options.context(context)
        .use_global_arguments(false)
        .enable_rosout(false)
        .start_parameter_services(false)
        .start_parameter_event_publisher(false);
      const auto fleet_node = std::make_shared<rclcpp::Node>("dds_bridge_fleet", ns, options);

      // Over the air the newest message is the one that matters: best
      // effort, and a lost one is the next one's to replace.
      const rclcpp::QoS wire = rclcpp::QoS(10).best_effort();
      rclcpp::SubscriptionOptions not_own;
      not_own.ignore_local_publications = true;
      std::vector<rclcpp::GenericPublisher::SharedPtr> publishers;
      std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions, from_robot;
      for (size_t i = 0; i < links.size(); ++i) {
        const Link & link = links[i];
        Carried & count = carried[i];
        const auto to_fleet = fleet_node->create_generic_publisher(link.fleet, link.type, wire);
        publishers.push_back(to_fleet);
        subscriptions.push_back(fleet_node->create_generic_subscription(
          link.fleet, link.type, wire,
          [to_robot = local_publishers[i], &count](Bytes message) {
            to_robot->publish(*message);
            ++count.in;
          },
          not_own));
        // Best effort matches a reliable writer as well.
        from_robot.push_back(node->create_generic_subscription(
          link.local_out, link.type, rclcpp::QoS(10).best_effort(),
          [to_fleet, &count](Bytes message) {
            to_fleet->publish(*message);
            ++count.out;
          }));
      }
      fleet.context = context;
      fleet.node = fleet_node;
      fleet.publishers = std::move(publishers);
      fleet.subscriptions = std::move(subscriptions);
      local_subscriptions = std::move(from_robot);
      fleet.spinner = std::thread([context, fleet_node]() {
        rclcpp::ExecutorOptions executor_options;
        executor_options.context = context;
        rclcpp::executors::SingleThreadedExecutor executor(executor_options);
        executor.add_node(fleet_node);
        executor.spin();
      });
      down.clear();
      RCLCPP_INFO(
        logger, "[dds_bridge] fleet domain %d is up on interface '%s': carrying %zu links",
        fleet_domain, interface.c_str(), links.size());
    } catch (const std::exception & e) {
      context->shutdown("the fleet's domain could not be opened");
      down = std::string("the fleet's domain could not be opened: ") + e.what();
      RCLCPP_ERROR(
        logger,
        "[dds_bridge] cannot open fleet domain %d on interface '%s' (peers: %s): %s. Nothing is "
        "carried; trying again in 10 s. Is the interface up with an address (`ip -br addr show "
        "%s`), and does every peer's name resolve? CycloneDDS's own line above has the cause",
        fleet_domain, interface.c_str(), joined(peers).c_str(), e.what(), interface.c_str());
    }
  };
  rclcpp::TimerBase::SharedPtr retry;
  if (configured) {
    open_fleet();
    retry = node->create_wall_timer(std::chrono::seconds(10), [&]() {
      if (fleet.node) {
        retry->cancel();
      } else {
        open_fleet();
      }
    });
  }

  // Once a minute, what was carried: a link with nothing going out or
  // nothing coming in is how a misconfigured fleet looks from one robot.
  const auto status = node->create_wall_timer(std::chrono::seconds(60), [&]() {
    if (!fleet.node) {
      RCLCPP_WARN(logger, "[dds_bridge] nothing is carried: %s", down.c_str());
      return;
    }
    for (size_t i = 0; i < links.size(); ++i) {
      const unsigned long long out = carried[i].out.exchange(0), in = carried[i].in.exchange(0);
      RCLCPP_INFO(
        logger, "[dds_bridge] last 60 s: %s -> %s: %llu sent; %s -> %s: %llu heard%s%s",
        links[i].local_out.c_str(), links[i].fleet.c_str(), out, links[i].fleet.c_str(),
        links[i].local_in.c_str(), in,
        out == 0 ? " -- nothing published on the robot's topic: is its sender running?" : "",
        in == 0
          ? " -- no other robot heard: does each bridge list the other's address in `peers`, with "
            "the same fleet_domain_id, on a network that lets its clients talk to each other?"
          : "");
    }
  });

  rclcpp::spin(node);

  // The signal shuts both contexts down; this is for any other way out.
  if (fleet.context) {
    fleet.context->shutdown("the bridge is stopping");
  }
  if (fleet.spinner.joinable()) {
    fleet.spinner.join();
  }
  rclcpp::shutdown();
  return 0;
}
