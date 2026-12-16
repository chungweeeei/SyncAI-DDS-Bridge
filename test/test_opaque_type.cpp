// The opaque type on a domain of its own: what is written is taken back as
// the same bytes, and the topic carries ROS's names. The wire path (bytes
// from the network) is checked against ROS endpoints on the rig, README.

#include <gtest/gtest.h>

#include <cstring>
#include <string>

#include "dds/dds.h"
#include "dds/ddsi/ddsi_serdata.h"
#include "syncai_dds_bridge/opaque_type.hpp"

using syncai_dds_bridge::Bytes;

TEST(OpaqueType, BytesWrittenAreTakenBackAsTheyWere)
{
  const dds_domainid_t id = 213;
  const dds_entity_t domain = dds_create_domain(
    id,
    "<CycloneDDS><Domain Id=\"any\"><General><AllowMulticast>false</AllowMulticast>"
    "<Interfaces><NetworkInterface name=\"lo\"/></Interfaces></General></Domain></CycloneDDS>");
  ASSERT_GT(domain, 0) << dds_strretcode(domain);
  const dds_entity_t pp = dds_create_participant(id, nullptr, nullptr);
  ASSERT_GT(pp, 0);
  const dds_entity_t topic = syncai_dds_bridge::createOpaqueTopic(
    pp, "rt/robot01/peer/heard", "std_msgs::msg::dds_::String_");
  ASSERT_GT(topic, 0) << dds_strretcode(topic);
  char name[64], type[64];
  ASSERT_GE(dds_get_name(topic, name, sizeof name), 0);
  ASSERT_GE(dds_get_type_name(topic, type, sizeof type), 0);
  EXPECT_STREQ(name, "rt/robot01/peer/heard");
  EXPECT_STREQ(type, "std_msgs::msg::dds_::String_");
  // A second topic of the type on the participant shares it.
  EXPECT_GT(syncai_dds_bridge::createOpaqueTopic(pp, "rt/x", "std_msgs::msg::dds_::String_"), 0);

  dds_qos_t * qos = dds_create_qos();
  dds_qset_reliability(qos, DDS_RELIABILITY_RELIABLE, DDS_MSECS(100));
  dds_qset_history(qos, DDS_HISTORY_KEEP_ALL, 0);
  const dds_entity_t reader = dds_create_reader(pp, topic, qos, nullptr);
  const dds_entity_t writer = dds_create_writer(pp, topic, qos, nullptr);
  dds_delete_qos(qos);
  ASSERT_GT(reader, 0);
  ASSERT_GT(writer, 0);

  // std_msgs/String "hi": CDR little-endian header, length 3, "hi\0".
  const unsigned char cdr[] = {0, 1, 0, 0, 3, 0, 0, 0, 'h', 'i', 0, 0};
  const Bytes message{cdr, sizeof cdr};
  ASSERT_EQ(dds_write(writer, &message), DDS_RETCODE_OK);

  ddsi_serdata * sample = nullptr;
  dds_sample_info_t info;
  ASSERT_EQ(dds_takecdr(reader, &sample, 1, &info, DDS_ANY_STATE), 1);
  ASSERT_TRUE(info.valid_data);
  const Bytes taken = syncai_dds_bridge::bytesOf(sample);
  ASSERT_EQ(taken.size, sizeof cdr);
  EXPECT_EQ(std::memcmp(taken.data, cdr, sizeof cdr), 0);
  ddsi_serdata_unref(sample);

  dds_delete(domain);
}
