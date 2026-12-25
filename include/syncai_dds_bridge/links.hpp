#ifndef SYNCAI_DDS_BRIDGE__LINKS_HPP_
#define SYNCAI_DDS_BRIDGE__LINKS_HPP_

// What the bridge carries and how its two DDS domains are wired, without ROS:
// the whitelist, the check that nothing it carries in can go back out, and
// the CycloneDDS configuration of each domain.

#include <string>
#include <vector>

namespace syncai_dds_bridge
{

// One whitelist entry. A robot's own topic goes out to the fleet's domain,
// and what the other robots sent there comes back in on another local topic.
struct Link
{
  std::string local_out;  // read on the robot's own domain; absolute once parsed
  std::string fleet;      // the topic every robot's bridge shares; absolute
  std::string local_in;   // published on the robot's own domain; absolute once parsed
  std::string type;       // e.g. std_msgs/msg/String
  bool reliable = false;  // between the robots; must be the same on every robot
};

// Reads the whitelist, one entry a line:
//   "<local out topic> <fleet topic> <local in topic> <type> [best_effort|reliable]"
// The last word is the link's delivery between the robots, best_effort when
// left out. Local names are resolved in `ns`, the node's namespace ("/" or
// "/robot01").
// False with `error` naming the line and what is wrong with it.
//
// Refused besides a malformed line: a local in-topic that is some entry's
// local out-topic. What came in from the fleet would be read straight back
// and sent out again, and every robot would hear every message for ever.
bool parseLinks(
  const std::vector<std::string> & lines, const std::string & ns, std::vector<Link> & out,
  std::string & error);

// The names ROS gives a topic and a type on DDS, which the bridge's own
// readers and writers must use to match ROS endpoints:
//   /robot01/peer/intent -> rt/robot01/peer/intent
//   std_msgs/msg/String  -> std_msgs::msg::dds_::String_
// Both take what parseLinks() accepted.
std::string ddsTopicName(const std::string & ros_topic);
std::string ddsTypeName(const std::string & ros_type);

// "a b,c" -> {a, b, c}: the peers parameter, addresses split on spaces and commas.
std::vector<std::string> splitList(const std::string & text);

// The CycloneDDS configuration of the robot's own domain: loopback, plus the
// stack's own non-loopback DDS addresses (the M20's Fast DDS whitelist; none on
// a CycloneDDS robot), no multicast -- for whichever domain is made next, since
// it is handed over in CYCLONEDDS_URI just before the participant is created
// (rmw_cyclonedds reads the variable per domain). An entry that is not a
// dotted address is dropped.
std::string localDomainConfig(const std::vector<std::string> & stack_addresses = {});

// The same for the fleet's domain: one interface, the other robots by
// address, no multicast. False with `error` for an interface or a peer that
// is not a plain name or address (they are written into XML).
bool fleetDomainConfig(
  const std::string & interface, const std::vector<std::string> & peers, std::string & xml,
  std::string & error);

}  // namespace syncai_dds_bridge

#endif  // SYNCAI_DDS_BRIDGE__LINKS_HPP_
