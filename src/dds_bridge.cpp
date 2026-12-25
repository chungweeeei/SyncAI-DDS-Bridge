#include "syncai_dds_bridge/dds_bridge.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include "dds/ddsi/ddsi_serdata.h"
#include "syncai_dds_bridge/opaque_type.hpp"

namespace syncai_dds_bridge
{

enum class Delivery { BestEffort, Reliable };

// Keep-last 10 QoS, deleted with this object.
struct Qos
{
  explicit Qos(Delivery delivery)
  {
    dds_qset_history(q, DDS_HISTORY_KEEP_LAST, 10);
    dds_qset_reliability(
      q, delivery == Delivery::Reliable ? DDS_RELIABILITY_RELIABLE : DDS_RELIABILITY_BEST_EFFORT,
      DDS_MSECS(100));
  }
  ~Qos() { dds_delete_qos(q); }
  Qos(const Qos &) = delete;
  Qos & operator=(const Qos &) = delete;

  dds_qos_t * q = dds_create_qos();
};

namespace
{

std::string joined(const std::vector<std::string> & list)
{
  std::string out;
  for (const std::string & s : list) {
    out += (out.empty() ? "" : ", ") + s;
  }
  return out.empty() ? "none" : out;
}

}  // namespace

DdsBridge::DdsBridge() : rclcpp::Node("dds_bridge") {}

DdsBridge::~DdsBridge()
{
  // The carrier writes through out_ / in_: stop it before anything goes.
  stopping_ = true;
  if (wake_ > 0) {
    dds_set_guardcondition(wake_, true);
  }
  if (carrier_.joinable()) {
    carrier_.join();
  }
  for (const dds_entity_t e : {waitset_, wake_, fleet_, local_}) {
    if (e > 0) {
      dds_delete(e);
    }
  }
}

bool DdsBridge::start()
{
  if (!readParameters() || !joinRobotDomain()) {
    return false;
  }
  carrier_ = std::thread([this]() { carry(); });
  if (down_.empty()) {
    openFleet();
    retry_ = create_wall_timer(std::chrono::seconds(10), [this]() { retryFleet(); });
  }
  status_ = create_wall_timer(std::chrono::seconds(60), [this]() { logStatus(); });
  return true;
}

bool DdsBridge::readParameters()
{
  fleet_domain_ = static_cast<int>(declare_parameter<int64_t>("fleet_domain_id", 42));
  interface_ = declare_parameter<std::string>("interface", "");
  peers_ = syncai_dds_bridge::splitList(declare_parameter<std::string>("peers", ""));
  const auto lines =
    declare_parameter<std::vector<std::string>>("links", std::vector<std::string>{});
  local_domain_ = rclcpp::contexts::get_global_default_context()->get_domain_id();

  std::string error;
  if (!syncai_dds_bridge::parseLinks(lines, get_namespace(), links_, error)) {
    RCLCPP_FATAL(
      get_logger(), "[dds_bridge] %s. Nothing is carried; fix `links` and restart",
      error.c_str());
    return false;
  }
  if (
    fleet_domain_ < 0 || fleet_domain_ > 232 ||
    static_cast<size_t>(fleet_domain_) == local_domain_) {
    RCLCPP_FATAL(
      get_logger(),
      "[dds_bridge] fleet_domain_id %d must be a DDS domain (0..232) other than this robot's own "
      "(%zu, ROS_DOMAIN_ID): on its own domain the robot's topics would leave it unfiltered",
      fleet_domain_, local_domain_);
    return false;
  }
  if (links_.empty()) {
    down_ = "`links` is empty";
  } else if (interface_.empty()) {
    down_ = "`interface` is not set (the network interface the robots reach each other on)";
  } else if (!syncai_dds_bridge::fleetDomainConfig(interface_, peers_, fleet_config_, error)) {
    RCLCPP_FATAL(
      get_logger(), "[dds_bridge] %s. Nothing is carried; fix it and restart", error.c_str());
    return false;
  }

  RCLCPP_INFO(
    get_logger(),
    "[dds_bridge] robot domain %zu (loopback) <-> fleet domain %d on interface '%s', peers: %s; "
    "%zu links%s%s",
    local_domain_, fleet_domain_, interface_.c_str(), joined(peers_).c_str(), links_.size(),
    down_.empty() ? "" : " -- not started: ", down_.c_str());
  if (down_.empty() && peers_.empty()) {
    RCLCPP_WARN(
      get_logger(),
      "[dds_bridge] `peers` is empty and multicast is off: this bridge finds no other robot by "
      "itself, and is heard only by those that list this robot's address");
  }
  return true;
}

// The bridge's own participant on the robot's domain, which rclcpp has
// already made, the waitset the carrier waits on, and the writers of what
// comes in.
bool DdsBridge::joinRobotDomain()
{
  local_ = dds_create_participant(static_cast<dds_domainid_t>(local_domain_), nullptr, nullptr);
  if (local_ < 0) {
    RCLCPP_FATAL(
      get_logger(), "[dds_bridge] cannot join this robot's domain %zu: %s", local_domain_,
      dds_strretcode(local_));
    return false;
  }

  waitset_ = dds_create_waitset(DDS_CYCLONEDDS_HANDLE);
  // Always attached: an empty waitset (no fleet yet) returns at once and the
  // carrier would spin. Triggered to stop it.
  wake_ = dds_create_guardcondition(DDS_CYCLONEDDS_HANDLE);
  dds_waitset_attach(waitset_, wake_, 0);

  out_.resize(links_.size());
  in_.resize(links_.size());
  // What comes in is written reliable, so a reader of either kind matches it.
  const Qos reliable(Delivery::Reliable);
  for (size_t i = 0; i < links_.size(); ++i) {
    const Link & link = links_[i];
    in_[i].to = createWriter(local_, link.local_in, link, reliable);
    if (in_[i].to < 0) {
      RCLCPP_FATAL(
        get_logger(), "[dds_bridge] cannot write %s (%s): %s", link.local_in.c_str(),
        link.type.c_str(), dds_strretcode(in_[i].to));
      return false;
    }
    RCLCPP_INFO(
      get_logger(), "[dds_bridge] link: %s -> fleet %s -> %s on the other robots (%s, %s)",
      link.local_out.c_str(), link.fleet.c_str(), link.local_in.c_str(), link.type.c_str(),
      link.reliable ? "reliable" : "best_effort");
  }
  return true;
}

// The fleet's side, made when its interface is there: with none (Wi-Fi not
// up yet, a robot on the bench) the domain cannot be created, and the timer
// keeps trying rather than leave a robot that joins the network later deaf
// for good. The robot's readers come with it, so nothing is taken that has
// nowhere to go.
void DdsBridge::openFleet()
{
  const dds_domainid_t id = static_cast<dds_domainid_t>(fleet_domain_);
  fleet_ = dds_create_domain(id, fleet_config_.c_str());
  if (fleet_ < 0) {
    return closeFleet("domain", fleet_);
  }
  const dds_entity_t participant = dds_create_participant(id, nullptr, nullptr);
  if (participant < 0) {
    return closeFleet("participant", participant);
  }

  // The robot's side is read best effort, which matches a publisher of either
  // kind. Over the air best effort too, a lost message being the next one's
  // to replace, unless the link says `reliable` -- on every robot, as a
  // reliable reader matches no best effort writer.
  const Qos from_stack(Delivery::BestEffort);
  for (size_t i = 0; i < links_.size(); ++i) {
    const Link & link = links_[i];
    const Delivery air = link.reliable ? Delivery::Reliable : Delivery::BestEffort;
    const Qos wire(air), not_own(air);
    dds_qset_ignorelocal(not_own.q, DDS_IGNORELOCAL_PARTICIPANT);
    out_[i].to = createWriter(participant, link.fleet, link, wire);
    if (out_[i].to < 0) {
      return closeFleet("writer " + link.fleet, out_[i].to);
    }
    const dds_entity_t from_fleet = createReader(participant, link.fleet, link, not_own, in_[i]);
    if (from_fleet < 0) {
      return closeFleet("reader " + link.fleet, from_fleet);
    }
    const dds_entity_t from_robot =
      createReader(local_, link.local_out, link, from_stack, out_[i]);
    if (from_robot < 0) {
      return closeFleet("reader " + link.local_out, from_robot);
    }
    from_robot_.push_back(from_robot);
  }
  down_.clear();
  RCLCPP_INFO(
    get_logger(), "[dds_bridge] fleet domain %d is up on interface '%s': carrying %zu links",
    fleet_domain_, interface_.c_str(), links_.size());
}

// Undoes a half-opened fleet side; the retry timer tries again.
void DdsBridge::closeFleet(const std::string & what, dds_return_t rc)
{
  for (const dds_entity_t r : from_robot_) {
    dds_delete(r);
  }
  from_robot_.clear();
  if (fleet_ > 0) {
    dds_delete(fleet_);  // and everything in it
  }
  fleet_ = 0;
  down_ = "the fleet's domain could not be opened: " + what + ": " + dds_strretcode(rc);
  RCLCPP_ERROR(
    get_logger(),
    "[dds_bridge] cannot open fleet domain %d on interface '%s' (peers: %s): %s. Nothing is "
    "carried; trying again in 10 s. Is the interface up with an address (`ip -br addr show "
    "%s`), and does every peer's name resolve? CycloneDDS's own line above has the cause",
    fleet_domain_, interface_.c_str(), joined(peers_).c_str(), down_.c_str(), interface_.c_str());
}

void DdsBridge::retryFleet()
{
  if (fleet_ > 0) {
    retry_->cancel();
  } else {
    openFleet();
  }
}

dds_entity_t DdsBridge::createWriter(
  dds_entity_t participant, const std::string & ros_topic, const Link & link, const Qos & qos)
{
  const dds_entity_t topic = createTopic(participant, ros_topic, link);
  return topic < 0 ? topic : dds_create_writer(participant, topic, qos.q, nullptr);
}

// A reader whose samples the carrier hands to `f`. Negative on failure.
dds_entity_t DdsBridge::createReader(
  dds_entity_t participant, const std::string & ros_topic, const Link & link, const Qos & qos,
  Forward & f)
{
  const dds_entity_t topic = createTopic(participant, ros_topic, link);
  if (topic < 0) {
    return topic;
  }
  f.from = dds_create_reader(participant, topic, qos.q, nullptr);
  if (f.from < 0) {
    return f.from;
  }
  // Deleting the reader deletes the condition and detaches it.
  const dds_entity_t data = dds_create_readcondition(f.from, DDS_ANY_STATE);
  if (data < 0) {
    return data;
  }
  const dds_return_t rc = dds_waitset_attach(waitset_, data, reinterpret_cast<dds_attach_t>(&f));
  return rc < 0 ? rc : f.from;
}

dds_entity_t DdsBridge::createTopic(
  dds_entity_t participant, const std::string & ros_topic, const Link & link)
{
  return syncai_dds_bridge::createOpaqueTopic(
    participant, syncai_dds_bridge::ddsTopicName(ros_topic),
    syncai_dds_bridge::ddsTypeName(link.type));
}

// One thread carries both ways, woken by the waitset over both domains'
// readers. Never a listener: a listener runs on a thread of its reader's
// domain, and CycloneDDS aborts on a write from there to another domain's
// writer.
void DdsBridge::carry()
{
  dds_attach_t ready[64];
  while (!stopping_) {
    const dds_return_t n = dds_waitset_wait(waitset_, ready, 64, DDS_SECS(1));
    for (dds_return_t i = 0; i < std::min<dds_return_t>(n, 64); ++i) {
      if (ready[i]) {
        forward(*reinterpret_cast<Forward *>(ready[i]));
      }
    }
  }
}

void DdsBridge::forward(Forward & f)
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

// Once a minute, what was carried: a link with nothing going out or
// nothing coming in is how a misconfigured fleet looks from one robot.
void DdsBridge::logStatus()
{
  if (fleet_ <= 0) {
    RCLCPP_WARN(get_logger(), "[dds_bridge] nothing is carried: %s", down_.c_str());
    return;
  }
  for (size_t i = 0; i < links_.size(); ++i) {
    const unsigned long long sent = out_[i].count.exchange(0), heard = in_[i].count.exchange(0);
    RCLCPP_INFO(
      get_logger(), "[dds_bridge] last 60 s: %s -> %s: %llu sent; %s -> %s: %llu heard%s%s",
      links_[i].local_out.c_str(), links_[i].fleet.c_str(), sent, links_[i].fleet.c_str(),
      links_[i].local_in.c_str(), heard,
      sent == 0 ? " -- nothing published on the robot's topic: is its sender running?" : "",
      heard == 0
        ? " -- no other robot heard: does each bridge list the other's address in `peers`, with "
          "the same fleet_domain_id and the same `reliable` on this link, on a network that lets "
          "its clients talk to each other?"
        : "");
  }
}

}  // namespace syncai_dds_bridge
