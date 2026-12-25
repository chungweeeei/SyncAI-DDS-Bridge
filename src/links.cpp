#include "syncai_dds_bridge/links.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace syncai_dds_bridge
{

namespace
{

std::vector<std::string> words(const std::string & text)
{
  std::istringstream in(text);
  std::vector<std::string> out;
  for (std::string w; in >> w;) {
    out.push_back(w);
  }
  return out;
}

// Letters, digits and `extra`, and not empty: what may go into a topic name
// here, and into an XML attribute below without escaping.
bool plain(const std::string & s, const std::string & extra)
{
  return !s.empty() && std::all_of(s.begin(), s.end(), [&](unsigned char c) {
    return std::isalnum(c) || extra.find(static_cast<char>(c)) != std::string::npos;
  });
}

bool topicName(const std::string & s)
{
  return plain(s, "_/") && s.back() != '/' && s.find("//") == std::string::npos;
}

std::string resolve(const std::string & name, const std::string & ns)
{
  if (name.front() == '/') {
    return name;
  }
  return (ns.empty() || ns == "/" ? std::string() : ns) + "/" + name;
}

}  // namespace

bool parseLinks(
  const std::vector<std::string> & lines, const std::string & ns, std::vector<Link> & out,
  std::string & error)
{
  out.clear();
  for (const std::string & line : lines) {
    const std::string where = "link \"" + line + "\": ";
    const std::vector<std::string> w = words(line);
    if (w.size() != 4 && w.size() != 5) {
      error = where + "has " + std::to_string(w.size()) +
              " words, wants 4 or 5: <local out topic> <fleet topic> <local in topic> <type> "
              "[best_effort|reliable]";
      return false;
    }
    if (w.size() == 5 && w[4] != "best_effort" && w[4] != "reliable") {
      error = where + "'" + w[4] + "' is neither best_effort nor reliable";
      return false;
    }
    for (size_t i = 0; i < 3; ++i) {
      if (!topicName(w[i])) {
        error = where + "'" + w[i] + "' is not a topic name (letters, digits, _ and /)";
        return false;
      }
    }
    if (w[1].front() != '/') {
      error = where + "the fleet topic '" + w[1] +
              "' is relative: it must be the same name on every robot, so write it with a "
              "leading /";
      return false;
    }
    // pkg/msg/Type
    const size_t a = w[3].find('/'), b = w[3].rfind('/');
    if (!plain(w[3], "_/") || a == std::string::npos || a == b || a == 0 || b + 1 == w[3].size()) {
      error = where + "'" + w[3] + "' is not a message type (as std_msgs/msg/String)";
      return false;
    }
    out.push_back({resolve(w[0], ns), w[1], resolve(w[2], ns), w[3], w.back() == "reliable"});
  }
  for (const Link & in : out) {
    for (const Link & other : out) {
      if (in.local_in == other.local_out) {
        error = "links: '" + in.local_in + "' is where '" + in.fleet +
                "' comes in and also what goes out to '" + other.fleet +
                "': everything heard from the fleet would be sent back to it. What comes in "
                "must be published on a topic no link reads";
        return false;
      }
    }
  }
  return true;
}

std::string ddsTopicName(const std::string & ros_topic) {return "rt" + ros_topic;}

std::string ddsTypeName(const std::string & ros_type)
{
  const size_t a = ros_type.find('/'), b = ros_type.rfind('/');
  return ros_type.substr(0, a) + "::" + ros_type.substr(a + 1, b - a - 1) + "::dds_::" +
         ros_type.substr(b + 1) + "_";
}

std::vector<std::string> splitList(const std::string & text)
{
  std::string spaced = text;
  std::replace(spaced.begin(), spaced.end(), ',', ' ');
  return words(spaced);
}

std::string localDomainConfig(const std::vector<std::string> & stack_addresses)
{
  // MaxAutoParticipantIndex: this participant pings that many others on
  // loopback. Above the stack's own 25, because on a Fast DDS robot (the
  // M20) the planner's participant may sit past it and nothing else would
  // make the two find each other without multicast.
  // stack_addresses: Fast DDS announces only its non-loopback whitelisted
  // addresses, so an lo-only participant never matches the M20's stack.
  std::string interfaces = "<NetworkInterface name=\"lo\"/>";
  std::string peers = "<Peer address=\"127.0.0.1\"/>";
  for (const std::string & a : stack_addresses) {
    if (!plain(a, ".")) {
      continue;
    }
    interfaces += "<NetworkInterface address=\"" + a + "\"/>";
    peers += "<Peer address=\"" + a + "\"/>";
  }
  return "<CycloneDDS><Domain Id=\"any\"><General><AllowMulticast>false</AllowMulticast>"
         "<Interfaces>" + interfaces + "</Interfaces></General>"
         "<Discovery><ParticipantIndex>auto</ParticipantIndex>"
         "<MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>"
         "<Peers>" + peers + "</Peers></Discovery></Domain></CycloneDDS>";
}

bool fleetDomainConfig(
  const std::string & interface, const std::vector<std::string> & peers, std::string & xml,
  std::string & error)
{
  if (!plain(interface, "._-")) {
    error = "interface '" + interface + "' is not a network interface's name (as wlan0)";
    return false;
  }
  std::string list;
  for (const std::string & peer : peers) {
    if (!plain(peer, ".:_-[]")) {
      error = "peer '" + peer + "' is not an address or a host name (as 192.168.1.12)";
      return false;
    }
    list += "<Peer address=\"" + peer + "\"/>";
  }
  xml =
    "<CycloneDDS><Domain Id=\"any\"><General><AllowMulticast>false</AllowMulticast>"
    "<Interfaces><NetworkInterface name=\"" +
    interface +
    "\"/></Interfaces></General>"
    "<Discovery><ParticipantIndex>auto</ParticipantIndex><Peers>" +
    list + "</Peers></Discovery></Domain></CycloneDDS>";
  return true;
}

}  // namespace syncai_dds_bridge
