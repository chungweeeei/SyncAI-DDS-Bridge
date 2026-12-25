// The whitelist and the two domains' configuration, without ROS or DDS.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "syncai_dds_bridge/links.hpp"

using namespace syncai_dds_bridge;  // NOLINT

namespace
{

const char kIntent[] = "peer/intent /fleet/peer_intent peer/heard std_msgs/msg/String";

std::string refused(const std::vector<std::string> & lines, const std::string & ns = "/robot01")
{
  std::vector<Link> links;
  std::string error;
  return parseLinks(lines, ns, links, error) ? "" : error;
}

}  // namespace

TEST(Links, AnEntryIsResolvedInTheRobotsNamespace)
{
  std::vector<Link> links;
  std::string error;
  ASSERT_TRUE(parseLinks({kIntent}, "/robot01", links, error)) << error;
  ASSERT_EQ(links.size(), 1u);
  EXPECT_EQ(links[0].local_out, "/robot01/peer/intent");
  EXPECT_EQ(links[0].fleet, "/fleet/peer_intent");
  EXPECT_EQ(links[0].local_in, "/robot01/peer/heard");
  EXPECT_EQ(links[0].type, "std_msgs/msg/String");
  // No namespace, and a name already absolute.
  ASSERT_TRUE(parseLinks({"/a/out  /f   in std_msgs/msg/String"}, "/", links, error)) << error;
  EXPECT_EQ(links[0].local_out, "/a/out");
  EXPECT_EQ(links[0].local_in, "/in");
  // No entry is no error: the bridge then carries nothing.
  EXPECT_TRUE(parseLinks({}, "/robot01", links, error));
  EXPECT_TRUE(links.empty());
}

TEST(Links, WhatComesInNeverGoesBackOut)
{
  // The same topic in and out: a message heard from the fleet is sent back.
  EXPECT_NE(
    refused({"peer/intent /fleet/x peer/intent std_msgs/msg/String"}).find("sent back"),
    std::string::npos);
  // Through a second entry, and written two ways.
  EXPECT_NE(refused({kIntent, "/robot01/peer/heard /fleet/y other std_msgs/msg/String"}), "");
  EXPECT_EQ(refused({kIntent, "peer/heard2 /fleet/y other std_msgs/msg/String"}), "");
}

TEST(Links, AMalformedEntryIsRefusedWithItsReason)
{
  EXPECT_NE(refused({"peer/intent /fleet/x peer/heard"}).find("3 words"), std::string::npos);
  EXPECT_NE(
    refused({"peer/intent fleet/x peer/heard std_msgs/msg/String"}).find("relative"),
    std::string::npos);
  EXPECT_NE(
    refused({"peer/intent /fleet/x peer/heard String"}).find("message type"), std::string::npos);
  EXPECT_NE(refused({"peer/intent /fleet/x peer/heard std_msgs/String/"}), "");
  EXPECT_NE(refused({"~/intent /fleet/x peer/heard std_msgs/msg/String"}), "");
  EXPECT_NE(refused({"peer//intent /fleet/x peer/heard std_msgs/msg/String"}), "");
  EXPECT_NE(refused({kIntent, ""}).find("0 words"), std::string::npos);
}

TEST(Links, AFifthWordIsTheLinksDelivery)
{
  std::vector<Link> links;
  std::string error;
  ASSERT_TRUE(
    parseLinks(
      {kIntent, "cmd/out /fleet/cmd cmd/heard std_msgs/msg/String reliable",
        "s/out /fleet/s s/heard std_msgs/msg/String best_effort"},
      "/robot01", links, error))
    << error;
  EXPECT_FALSE(links[0].reliable);  // left out
  EXPECT_TRUE(links[1].reliable);
  EXPECT_FALSE(links[2].reliable);
  EXPECT_NE(refused({std::string(kIntent) + " latched"}).find("'latched'"), std::string::npos);
  EXPECT_NE(
    refused({std::string(kIntent) + " reliable reliable"}).find("6 words"), std::string::npos);
}

TEST(Links, NamesOnDdsAreRosOwn)
{
  EXPECT_EQ(ddsTopicName("/robot01/peer/intent"), "rt/robot01/peer/intent");
  EXPECT_EQ(ddsTopicName("/fleet/peer_intent"), "rt/fleet/peer_intent");
  EXPECT_EQ(ddsTypeName("std_msgs/msg/String"), "std_msgs::msg::dds_::String_");
  EXPECT_EQ(ddsTypeName("nav_msgs/msg/Path"), "nav_msgs::msg::dds_::Path_");
}

TEST(Config, TheFleetsDomainIsOneInterfaceAndThePeersByAddress)
{
  EXPECT_EQ(
    splitList(" 192.168.1.12, 192.168.1.13 robot04.local"),
    (std::vector<std::string>{"192.168.1.12", "192.168.1.13", "robot04.local"}));
  EXPECT_TRUE(splitList("").empty());

  std::string xml, error;
  ASSERT_TRUE(fleetDomainConfig("wlP1p1s0", {"192.168.1.12", "robot04.local"}, xml, error))
    << error;
  EXPECT_NE(xml.find("<NetworkInterface name=\"wlP1p1s0\"/>"), std::string::npos);
  EXPECT_NE(
    xml.find("<Peer address=\"192.168.1.12\"/><Peer address=\"robot04.local\"/>"),
    std::string::npos);
  EXPECT_NE(xml.find("<AllowMulticast>false</AllowMulticast>"), std::string::npos);
  // Nothing that is not a name reaches the XML.
  EXPECT_FALSE(fleetDomainConfig("", {}, xml, error));
  EXPECT_FALSE(fleetDomainConfig("wlan0\"/><x", {}, xml, error));
  EXPECT_FALSE(fleetDomainConfig("wlan0", {"1.2.3.4\"/>"}, xml, error));
  EXPECT_NE(error.find("1.2.3.4"), std::string::npos);
  // The robot's own domain never leaves loopback.
  EXPECT_NE(localDomainConfig().find("<NetworkInterface name=\"lo\"/>"), std::string::npos);
  EXPECT_EQ(localDomainConfig().find("wl"), std::string::npos);
  // ...but joins the stack where a Fast DDS stack announces itself.
  const std::string m20 = localDomainConfig({"10.21.31.120", "bad\"/><x"});
  EXPECT_NE(m20.find("<NetworkInterface address=\"10.21.31.120\"/>"), std::string::npos);
  EXPECT_NE(m20.find("<Peer address=\"10.21.31.120\"/>"), std::string::npos);
  EXPECT_EQ(m20.find("bad"), std::string::npos);
}
