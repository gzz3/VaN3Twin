#ifndef GLOBAL_PACKET_DROP_CONTROLLER_H
#define GLOBAL_PACKET_DROP_CONTROLLER_H

#include "ns3/mobility-model.h"
#include "ns3/nstime.h"
#include "ns3/packet.h"
#include "ns3/ptr.h"
#include "ns3/yans-wifi-phy.h"

#include <map>
#include <string>

namespace ns3 {

class GlobalPacketDropController
{
public:
  static GlobalPacketDropController& GetInstance ();
  bool CheckIsNeedDrop (Time txTime, Ptr<YansWifiPhy> sender, std::string deviceType, Ptr<const Packet> pkt);
  static uint32_t GetDropCount ();

private:
  struct DeviceInfo
  {
    Ptr<YansWifiPhy> sender;
    std::string deviceType;
  };

  GlobalPacketDropController ();
  GlobalPacketDropController (const GlobalPacketDropController&) = delete;
  GlobalPacketDropController& operator= (const GlobalPacketDropController&) = delete;

  bool DetectConflict (Ptr<MobilityModel> senderMobility, std::string deviceType);
  void CleanOldEntries (Time txTime);

  std::map<Time, DeviceInfo> m_registeredSends;
  Time m_currentSlotStart;
  Time m_slotDuration;
  static uint32_t m_dropCount;
};

} // namespace ns3

#endif // GLOBAL_PACKET_DROP_CONTROLLER_H
