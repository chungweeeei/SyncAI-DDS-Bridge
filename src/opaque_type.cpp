// The opaque type, built as rmw_cyclonedds builds its own (serdata.cpp): a
// serdata that is the sample's serialized bytes, read off the received
// fragments as they are. Keyless, like every ROS type.

#include "syncai_dds_bridge/opaque_type.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

#include "dds/ddsi/ddsi_serdata.h"
#include "dds/ddsi/ddsi_sertype.h"
#include "dds/ddsi/q_radmin.h"

namespace syncai_dds_bridge
{

namespace
{

struct Data : ddsi_serdata
{
  std::vector<unsigned char> bytes;
};

Data * newData(const ddsi_sertype * type, ddsi_serdata_kind kind, size_t size = 0)
{
  auto * d = new Data;
  ddsi_serdata_init(d, type, kind);
  d->hash = type->serdata_basehash;
  d->bytes.resize(size);
  return d;
}

const Data * data(const ddsi_serdata * d) {return static_cast<const Data *>(d);}

// --- serdata ---

bool eqkey(const ddsi_serdata *, const ddsi_serdata *) {return true;}

uint32_t size(const ddsi_serdata * d) {return static_cast<uint32_t>(data(d)->bytes.size());}

ddsi_serdata * fromSer(
  const ddsi_sertype * type, ddsi_serdata_kind kind, const nn_rdata * frag, size_t size)
{
  Data * d = newData(type, kind, size);
  uint32_t off = 0;
  for (; frag; frag = frag->nextfrag) {
    if (frag->maxp1 > off) {  // fragments may overlap: copy only what is new
      const unsigned char * payload =
        NN_RMSG_PAYLOADOFF(frag->rmsg, NN_RDATA_PAYLOAD_OFF(frag));
      memcpy(d->bytes.data() + off, payload + off - frag->min, frag->maxp1 - off);
      off = frag->maxp1;
    }
  }
  return d;
}

ddsi_serdata * fromSerIov(
  const ddsi_sertype * type, ddsi_serdata_kind kind, ddsrt_msg_iovlen_t niov,
  const ddsrt_iovec_t * iov, size_t size)
{
  Data * d = newData(type, kind, size);
  size_t off = 0;
  for (ddsrt_msg_iovlen_t i = 0; i < niov && off < size; ++i) {
    const size_t n = std::min<size_t>(iov[i].iov_len, size - off);
    memcpy(d->bytes.data() + off, iov[i].iov_base, n);
    off += n;
  }
  return d;
}

ddsi_serdata * fromKeyhash(const ddsi_sertype * type, const ddsi_keyhash *)
{
  return newData(type, SDK_KEY);
}

ddsi_serdata * fromSample(const ddsi_sertype * type, ddsi_serdata_kind kind, const void * sample)
{
  if (kind != SDK_DATA) {
    return newData(type, kind);
  }
  const auto * in = static_cast<const Bytes *>(sample);
  Data * d = newData(type, kind, in->size);
  memcpy(d->bytes.data(), in->data, in->size);
  return d;
}

void toSer(const ddsi_serdata * d, size_t off, size_t sz, void * buf)
{
  memcpy(buf, data(d)->bytes.data() + off, sz);
}

ddsi_serdata * toSerRef(const ddsi_serdata * d, size_t off, size_t sz, ddsrt_iovec_t * ref)
{
  ref->iov_base = const_cast<unsigned char *>(data(d)->bytes.data()) + off;
  ref->iov_len = static_cast<ddsrt_iov_len_t>(sz);
  return ddsi_serdata_ref(d);
}

void toSerUnref(ddsi_serdata * d, const ddsrt_iovec_t *) {ddsi_serdata_unref(d);}

// Only dds_takecdr() reads this type: there is no sample to fill.
bool toSample(const ddsi_serdata *, void *, void **, void *) {return false;}

ddsi_serdata * toUntyped(const ddsi_serdata * d)
{
  Data * key = newData(d->type, SDK_KEY);
  key->type = nullptr;
  return key;
}

bool untypedToSample(const ddsi_sertype *, const ddsi_serdata *, void *, void **, void *)
{
  return true;  // keyless: no key to fill
}

void freeData(ddsi_serdata * d) {delete static_cast<Data *>(d);}

size_t print(const ddsi_sertype *, const ddsi_serdata * d, char * buf, size_t bufsize)
{
  return static_cast<size_t>(snprintf(buf, bufsize, "%zu bytes", data(d)->bytes.size()));
}

void keyhash(const ddsi_serdata *, ddsi_keyhash * buf, bool) {memset(buf->value, 0, 16);}

// --- sertype ---

void freeType(ddsi_sertype * tp)
{
  ddsi_sertype_fini(tp);
  delete tp;
}
void zeroSamples(const ddsi_sertype *, void *, size_t) {}
void reallocSamples(void ** ptrs, const ddsi_sertype *, void *, size_t, size_t)
{
  *ptrs = nullptr;
}
void freeSamples(const ddsi_sertype *, void **, size_t, dds_free_op_t) {}
// ddsi_sertype_equal() has compared the names and the ops already.
bool equalType(const ddsi_sertype *, const ddsi_sertype *) {return true;}
uint32_t hashType(const ddsi_sertype *) {return 0;}

// Assigned by name: the struct's layout depends on DDS_HAS_SHM.
const ddsi_serdata_ops & dataOps()
{
  static const ddsi_serdata_ops ops = [] {
      ddsi_serdata_ops o{};
      o.eqkey = eqkey;
      o.get_size = size;
      o.from_ser = fromSer;
      o.from_ser_iov = fromSerIov;
      o.from_keyhash = fromKeyhash;
      o.from_sample = fromSample;
      o.to_ser = toSer;
      o.to_ser_ref = toSerRef;
      o.to_ser_unref = toSerUnref;
      o.to_sample = toSample;
      o.to_untyped = toUntyped;
      o.untyped_to_sample = untypedToSample;
      o.free = freeData;
      o.print = print;
      o.get_keyhash = keyhash;
      return o;
    }();
  return ops;
}

const ddsi_sertype_ops & typeOps()
{
  static const ddsi_sertype_ops ops = [] {
      ddsi_sertype_ops o{};
      o.version = ddsi_sertype_v0;
      o.free = freeType;
      o.zero_samples = zeroSamples;
      o.realloc_samples = reallocSamples;
      o.free_samples = freeSamples;
      o.equal = equalType;
      o.hash = hashType;
      return o;
    }();
  return ops;
}

}  // namespace

dds_entity_t createOpaqueTopic(
  dds_entity_t participant, const std::string & dds_topic_name, const std::string & dds_type_name)
{
  auto * type = new ddsi_sertype;
  ddsi_sertype_init(type, dds_type_name.c_str(), &typeOps(), &dataOps(), true);
  // XCDR1 only, as rmw_cyclonedds's types: an XCDR2 writer matches no ROS reader.
  type->allowed_data_representation = DDS_DATA_REPRESENTATION_FLAG_XCDR1;
  ddsi_sertype * used = type;
  const dds_entity_t topic = dds_create_topic_sertype(
    participant, dds_topic_name.c_str(), &used, nullptr, nullptr, nullptr);
  if (topic < 0) {
    ddsi_sertype_unref(type);
  }
  return topic;
}

Bytes bytesOf(const ddsi_serdata * sample)
{
  return {data(sample)->bytes.data(), data(sample)->bytes.size()};
}

}  // namespace syncai_dds_bridge
