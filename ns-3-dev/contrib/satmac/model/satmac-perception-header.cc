#include "satmac-perception-header.h"

#include "ns3/simulator.h"

namespace ns3
{

NS_OBJECT_ENSURE_REGISTERED (SatmacPerceptionHeader);

SatmacPerceptionHeader::SatmacPerceptionHeader ()
  : m_senderId (0),
    m_sequenceNumber (0),
    m_objectCount (0),
    m_timestampUs (0)
{
}

TypeId
SatmacPerceptionHeader::GetTypeId ()
{
  static TypeId tid = TypeId ("ns3::SatmacPerceptionHeader")
                        .SetParent<Header> ()
                        .SetGroupName ("Satmac")
                        .AddConstructor<SatmacPerceptionHeader> ();
  return tid;
}

TypeId
SatmacPerceptionHeader::GetInstanceTypeId () const
{
  return GetTypeId ();
}

void
SatmacPerceptionHeader::SetSenderId (uint32_t senderId)
{
  m_senderId = senderId;
}

uint32_t
SatmacPerceptionHeader::GetSenderId () const
{
  return m_senderId;
}

void
SatmacPerceptionHeader::SetSequenceNumber (uint32_t sequenceNumber)
{
  m_sequenceNumber = sequenceNumber;
}

uint32_t
SatmacPerceptionHeader::GetSequenceNumber () const
{
  return m_sequenceNumber;
}

void
SatmacPerceptionHeader::SetObjectCount (uint16_t objectCount)
{
  m_objectCount = objectCount;
}

uint16_t
SatmacPerceptionHeader::GetObjectCount () const
{
  return m_objectCount;
}

void
SatmacPerceptionHeader::SetTimestamp (Time timestamp)
{
  m_timestampUs = timestamp.GetMicroSeconds ();
}

Time
SatmacPerceptionHeader::GetTimestamp () const
{
  return MicroSeconds (m_timestampUs);
}

uint32_t
SatmacPerceptionHeader::GetSerializedSize () const
{
  return 4 + 4 + 2 + 8;
}

void
SatmacPerceptionHeader::Serialize (Buffer::Iterator start) const
{
  start.WriteHtonU32 (m_senderId);
  start.WriteHtonU32 (m_sequenceNumber);
  start.WriteHtonU16 (m_objectCount);
  start.WriteHtonU64 (m_timestampUs);
}

uint32_t
SatmacPerceptionHeader::Deserialize (Buffer::Iterator start)
{
  m_senderId = start.ReadNtohU32 ();
  m_sequenceNumber = start.ReadNtohU32 ();
  m_objectCount = start.ReadNtohU16 ();
  m_timestampUs = start.ReadNtohU64 ();
  return GetSerializedSize ();
}

void
SatmacPerceptionHeader::Print (std::ostream& os) const
{
  os << "senderId=" << m_senderId << " sequenceNumber=" << m_sequenceNumber
     << " objectCount=" << m_objectCount << " timestampUs=" << m_timestampUs;
}

} // namespace ns3

