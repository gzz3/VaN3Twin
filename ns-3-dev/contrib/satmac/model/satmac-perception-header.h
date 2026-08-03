#ifndef SATMAC_PERCEPTION_HEADER_H
#define SATMAC_PERCEPTION_HEADER_H

#include "ns3/header.h"
#include "ns3/nstime.h"

#include <cstdint>
#include <ostream>

namespace ns3
{

/**
 * Lightweight header for perception payloads carried by the migrated SATMAC path.
 *
 * The actual perceived-object payload can evolve separately. This header gives
 * the MAC/application bridge a stable first packet format without touching
 * existing Wi-Fi, WAVE, or cooperative perception modules.
 */
class SatmacPerceptionHeader : public Header
{
public:
  SatmacPerceptionHeader ();

  static TypeId GetTypeId ();
  TypeId GetInstanceTypeId () const override;

  void SetSenderId (uint32_t senderId);
  uint32_t GetSenderId () const;

  void SetSequenceNumber (uint32_t sequenceNumber);
  uint32_t GetSequenceNumber () const;

  void SetObjectCount (uint16_t objectCount);
  uint16_t GetObjectCount () const;

  void SetTimestamp (Time timestamp);
  Time GetTimestamp () const;

  uint32_t GetSerializedSize () const override;
  void Serialize (Buffer::Iterator start) const override;
  uint32_t Deserialize (Buffer::Iterator start) override;
  void Print (std::ostream& os) const override;

private:
  uint32_t m_senderId;
  uint32_t m_sequenceNumber;
  uint16_t m_objectCount;
  uint64_t m_timestampUs;
};

} // namespace ns3

#endif // SATMAC_PERCEPTION_HEADER_H

