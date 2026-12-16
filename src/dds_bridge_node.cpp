// The whitelist bridge between a robot's own DDS domain, which never leaves
// loopback, and the fleet's, which the robots share over one network
// interface. One process; the messages are carried by CycloneDDS's own API,
// one participant in each domain, as bytes (opaque_type.hpp) under the names
// ROS gives them on DDS, so `ros2 topic echo` reads what the bridge writes.
// rclcpp is here for the parameters, the log and the timers. README.md has the
// design; links.hpp the whitelist and the two domains' configuration.
//
// A robot's own messages only go out, and what comes in is never sent back:
//   1. the fleet-side reader ignores this participant's writers;
//   2. what comes in is published on a local topic no link reads
//      (parseLinks() refuses a whitelist where one would);
//   3. the reader of a carried topic drops what carries its own robot_id.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "dds/dds.h"
#include "dds/ddsi/ddsi_serdata.h"
#include "rclcpp/rclcpp.hpp"
#include "syncai_dds_bridge/links.hpp"
#include "syncai_dds_bridge/opaque_type.hpp"

namespace
{

using syncai_dds_bridge::Link;

// One direction of one link: what `from` takes is written to `to`.
struct Forward
{
  dds_entity_t from = 0, to = 0;
  std::atomic<uint64_t> count{0};  // since the last status line
};

// On the bridge's own thread, never in a listener: a listener runs on a
// thread of the reader's domain, and CycloneDDS aborts on a write from there
// to another domain's writer.
void forward(Forward & f)
{
  ddsi_serdata * samples[16];
  dds_sample_info_t info[16];
  int n;
  while ((n = dds_takecdr(f.from, samples, 16, info, DDS_ANY_STATE)) > 0) {
    for (int i = 0; i < n; ++i) {
      if (info[i].valid_data) {
        const syncai_dds_bridge::Bytes bytes = syncai_dds_bridge::bytesOf(samples[i]);
        if (dds_write(f.to, &bytes) >= 0) {
          ++f.count;
        }
      }
      ddsi_serdata_unref(samples[i]);
    }
  }
}

// A reader whose samples `waitset` hands to `f`, or a writer (`f` null), on a
// topic of `link`'s type. Negative on failure.
dds_entity_t endpoint(
  dds_entity_t participant, const std::string & ros_topic, const Link & link,
  const dds_qos_t * qos, dds_entity_t waitset = 0, Forward * f = nullptr)
{
  const dds_entity_t topic = syncai_dds_bridge::createOpaqueTopic(
    participant, syncai_dds_bridge::ddsTopicName(ros_topic),
    syncai_dds_bridge::ddsTypeName(link.type));
  if (topic < 0 || !f) {
    return topic < 0 ? topic : dds_create_writer(participant, topic, qos, nullptr);
  }
  f->from = dds_create_reader(participant, topic, qos, nullptr);
  if (f->from < 0) {
    return f->from;
  }
  // Deleting the reader deletes the condition and detaches it.
  const dds_entity_t data = dds_create_readcondition(f->from, DDS_ANY_STATE);
  const dds_return_t rc = data < 0 ? data :
    dds_waitset_attach(waitset, data, reinterpret_cast<dds_attach_t>(f));
  return rc < 0 ? rc : f->from;
}

// Keep-last 10, best effort or reliable.
struct Qos
{
  explicit Qos(bool reliable)
  {
    dds_qset_history(q, DDS_HISTORY_KEEP_LAST, 10);
    dds_qset_reliability(
      q, reliable ? DDS_RELIABILITY_RELIABLE : DDS_RELIABILITY_BEST_EFFORT, DDS_MSECS(100));
  }
  ~Qos() {dds_delete_qos(q);}
  dds_qos_t * q = dds_create_qos();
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
  // Before the middleware is loaded. The robot's domain is made by
  // rmw_cyclonedds (the launch picks it) from CYCLONEDDS_URI, and the bridge's
  // own participant joins it; the container's value is the stack's file, on a
  // Fast DDS robot not even CycloneDDS's. ROS_LOCALHOST_ONLY would drop the
  // stack's non-loopback addresses. The fleet's domain is made below with
  // its configuration handed over directly.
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

  // The bridge's own participant on the robot's domain, which rclcpp has
  // already made: it joins it, with its configuration.
  const dds_entity_t local = dds_create_participant(
    static_cast<dds_domainid_t>(local_domain), nullptr, nullptr);
  if (local < 0) {
    RCLCPP_FATAL(
      logger, "[dds_bridge] cannot join this robot's domain %zu: %s", local_domain,
      dds_strretcode(local));
    rclcpp::shutdown();
    return 1;
  }
  // Per link, out (robot -> fleet) and in (fleet -> robot).
  std::deque<Forward> out(links.size()), in(links.size());
  // One thread carries both ways; a waitset of the library's own takes the
  // readers of both domains.
  const dds_entity_t waitset = dds_create_waitset(DDS_CYCLONEDDS_HANDLE);
  // Always attached: an empty waitset (no fleet yet) returns at once and the
  // thread would spin. Triggered to stop it.
  const dds_entity_t wake = dds_create_guardcondition(DDS_CYCLONEDDS_HANDLE);
  dds_waitset_attach(waitset, wake, 0);
  // What comes in is written reliable, so a reader of either kind matches it.
  {
    const Qos reliable(true);
    for (size_t i = 0; i < links.size(); ++i) {
      const Link & link = links[i];
      in[i].to = endpoint(local, link.local_in, link, reliable.q);
      if (in[i].to < 0) {
        RCLCPP_FATAL(
          logger, "[dds_bridge] cannot write %s (%s): %s", link.local_in.c_str(),
          link.type.c_str(), dds_strretcode(in[i].to));
        dds_delete(local);
        rclcpp::shutdown();
        return 1;
      }
      RCLCPP_INFO(
        logger, "[dds_bridge] link: %s -> fleet %s -> %s on the other robots (%s)",
        link.local_out.c_str(), link.fleet.c_str(), link.local_in.c_str(), link.type.c_str());
    }
  }

  std::atomic<bool> stopping{false};
  std::thread carrier([&]() {
    dds_attach_t ready[64];
    while (!stopping) {
      const dds_return_t n = dds_waitset_wait(waitset, ready, 64, DDS_SECS(1));
      for (dds_return_t i = 0; i < std::min<dds_return_t>(n, 64); ++i) {
        if (ready[i]) {
          forward(*reinterpret_cast<Forward *>(ready[i]));
        }
      }
    }
  });

  // The fleet's side, made when its interface is there: with none (Wi-Fi not
  // up yet, a robot on the bench) the domain cannot be created, and the
  // bridge keeps trying rather than leave a robot that joins the network
  // later deaf for good. The robot's readers come with it, so nothing is
  // taken that has nowhere to go.
  dds_entity_t fleet = 0;  // the fleet's domain; deleting it deletes all in it
  std::vector<dds_entity_t> from_robot;
  const auto open_fleet = [&]() {
    const auto fail = [&](const std::string & what, dds_return_t rc) {
      for (const dds_entity_t r : from_robot) {
        dds_delete(r);
      }
      from_robot.clear();
      if (fleet > 0) {
        dds_delete(fleet);
      }
      fleet = 0;
      down = "the fleet's domain could not be opened: " + what + ": " + dds_strretcode(rc);
      RCLCPP_ERROR(
        logger,
        "[dds_bridge] cannot open fleet domain %d on interface '%s' (peers: %s): %s. Nothing is "
        "carried; trying again in 10 s. Is the interface up with an address (`ip -br addr show "
        "%s`), and does every peer's name resolve? CycloneDDS's own line above has the cause",
        fleet_domain, interface.c_str(), joined(peers).c_str(), down.c_str(), interface.c_str());
    };
    const dds_domainid_t id = static_cast<dds_domainid_t>(fleet_domain);
    fleet = dds_create_domain(id, fleet_config.c_str());
    if (fleet < 0) {
      return fail("domain", fleet);
    }
    const dds_entity_t participant = dds_create_participant(id, nullptr, nullptr);
    if (participant < 0) {
      return fail("participant", participant);
    }
    // Over the air the newest message is the one that matters: best effort,
    // and a lost one is the next one's to replace.
    const Qos wire(false), not_own(false), from_stack(false);  // best effort matches either kind
    dds_qset_ignorelocal(not_own.q, DDS_IGNORELOCAL_PARTICIPANT);
    for (size_t i = 0; i < links.size(); ++i) {
      const Link & link = links[i];
      out[i].to = endpoint(participant, link.fleet, link, wire.q);
      if (out[i].to < 0) {
        return fail("writer " + link.fleet, out[i].to);
      }
      const dds_entity_t r = endpoint(participant, link.fleet, link, not_own.q, waitset, &in[i]);
      if (r < 0) {
        return fail("reader " + link.fleet, r);
      }
      const dds_entity_t l = endpoint(local, link.local_out, link, from_stack.q, waitset, &out[i]);
      if (l < 0) {
        return fail("reader " + link.local_out, l);
      }
      from_robot.push_back(l);
    }
    down.clear();
    RCLCPP_INFO(
      logger, "[dds_bridge] fleet domain %d is up on interface '%s': carrying %zu links",
      fleet_domain, interface.c_str(), links.size());
  };
  rclcpp::TimerBase::SharedPtr retry;
  if (configured) {
    open_fleet();
    retry = node->create_wall_timer(std::chrono::seconds(10), [&]() {
      if (fleet > 0) {
        retry->cancel();
      } else {
        open_fleet();
      }
    });
  }

  // Once a minute, what was carried: a link with nothing going out or
  // nothing coming in is how a misconfigured fleet looks from one robot.
  const auto status = node->create_wall_timer(std::chrono::seconds(60), [&]() {
    if (fleet <= 0) {
      RCLCPP_WARN(logger, "[dds_bridge] nothing is carried: %s", down.c_str());
      return;
    }
    for (size_t i = 0; i < links.size(); ++i) {
      const unsigned long long sent = out[i].count.exchange(0), heard = in[i].count.exchange(0);
      RCLCPP_INFO(
        logger, "[dds_bridge] last 60 s: %s -> %s: %llu sent; %s -> %s: %llu heard%s%s",
        links[i].local_out.c_str(), links[i].fleet.c_str(), sent, links[i].fleet.c_str(),
        links[i].local_in.c_str(), heard,
        sent == 0 ? " -- nothing published on the robot's topic: is its sender running?" : "",
        heard == 0
          ? " -- no other robot heard: does each bridge list the other's address in `peers`, with "
            "the same fleet_domain_id, on a network that lets its clients talk to each other?"
          : "");
    }
  });

  rclcpp::spin(node);

  // Before `out` / `in`, which the carrier writes through.
  stopping = true;
  dds_set_guardcondition(wake, true);
  carrier.join();
  dds_delete(waitset);
  dds_delete(wake);
  if (fleet > 0) {
    dds_delete(fleet);
  }
  dds_delete(local);
  rclcpp::shutdown();
  return 0;
}
