#ifndef SYNCAI_DDS_BRIDGE__OPAQUE_TYPE_HPP_
#define SYNCAI_DDS_BRIDGE__OPAQUE_TYPE_HPP_

// A CycloneDDS type that is only bytes: a ROS message's serialized form, CDR
// encapsulation header included, carried without knowing its fields. Under a
// ROS type name it matches rmw_cyclonedds's (and Fast DDS's) endpoints of that
// type, so what the bridge writes is a ROS message to `ros2 topic echo`.

#include <cstddef>
#include <string>

#include "dds/dds.h"

namespace syncai_dds_bridge
{

// What dds_write() takes on a topic of this type: the bytes are copied.
struct Bytes
{
  const void * data;
  size_t size;
};

// A new topic of the opaque type named `dds_type_name` (as
// std_msgs::msg::dds_::String_) on `participant`. Negative on failure, as
// every dds_create_*.
dds_entity_t createOpaqueTopic(
  dds_entity_t participant, const std::string & dds_topic_name, const std::string & dds_type_name);

// The bytes of a sample dds_takecdr() returned from a reader of such a topic;
// valid while the serdata is referenced.
Bytes bytesOf(const struct ddsi_serdata * sample);

}  // namespace syncai_dds_bridge

#endif  // SYNCAI_DDS_BRIDGE__OPAQUE_TYPE_HPP_
