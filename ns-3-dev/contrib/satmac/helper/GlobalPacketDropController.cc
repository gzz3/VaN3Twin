#include "GlobalPacketDropController.h"

#include "ns3/bsm-timetag.h"
#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"
#include "ns3/tdma-satmac.h"
#include "ns3/wifi-mac.h"
#include "ns3/wifi-net-device.h"
#include "ns3/yans-wifi-channel.h"

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("GlobalPacketDropController");

uint32_t GlobalPacketDropController::m_dropCount = 0;

namespace {

bool
SatmacDropDecision (Ptr<YansWifiPhy> sender,
                    Ptr<const Packet> packet,
                    const YansWifiChannel* channel)
{
  Ptr<NetDevice> netDevice = sender->GetDevice ();
  if (netDevice == 0 || netDevice->GetNode () == 0)
    {
      return false;
    }

  Ptr<Node> node = netDevice->GetNode ();
  if (node->GetNDevices () < 2)
    {
      return false;
    }

  Ptr<WifiNetDevice> tdma = DynamicCast<WifiNetDevice> (node->GetDevice (0));
  Ptr<WifiNetDevice> csma = DynamicCast<WifiNetDevice> (node->GetDevice (1));
  if (tdma == 0 || csma == 0)
    {
      return false;
    }

  std::string deviceType;
  if (PeekPointer (tdma->GetChannel ()) == channel)
    {
      deviceType = "tdma";
    }
  else if (PeekPointer (csma->GetChannel ()) == channel)
    {
      deviceType = "csma";
    }
  else
    {
      return false;
    }

  return GlobalPacketDropController::GetInstance ().CheckIsNeedDrop (Simulator::Now (),
                                                                     sender,
                                                                     deviceType,
                                                                     packet);
}

struct SatmacDropDecisionInstaller
{
  SatmacDropDecisionInstaller ()
  {
    YansWifiChannel::SetDropDecisionCallback (MakeCallback (&SatmacDropDecision));
  }
};

SatmacDropDecisionInstaller g_satmacDropDecisionInstaller;

} // namespace

GlobalPacketDropController&
GlobalPacketDropController::GetInstance ()
{
  static GlobalPacketDropController instance;
  return instance;
}

GlobalPacketDropController::GlobalPacketDropController ()
  : m_currentSlotStart (Simulator::Now ()),
    m_slotDuration (MilliSeconds (1))
{
}

bool
GlobalPacketDropController::CheckIsNeedDrop (Time txTime,
                                             Ptr<YansWifiPhy> sender,
                                             std::string deviceType,
                                             Ptr<const Packet> pkt)
{
  if ((txTime - m_currentSlotStart).GetMilliSeconds () >= m_slotDuration.GetMilliSeconds ())
    {
      CleanOldEntries (txTime);
      m_currentSlotStart = txTime;
    }

  m_registeredSends[txTime] = {sender, deviceType};

  BsmTimeTag tag;
  if (DetectConflict (sender->GetMobility (), deviceType) && pkt->PeekPacketTag (tag))
    {
      ++m_dropCount;
      Ptr<Node> senderNode = sender->GetDevice ()->GetNode ();
      Ptr<WifiNetDevice> device = DynamicCast<WifiNetDevice> (senderNode->GetDevice (0));
      if (device)
        {
          Ptr<WifiMac> mac = device->GetMac ();
          PointerValue value;
          Ptr<TdmaSatmac> satmac;
          if (mac && mac->GetAttributeFailSafe ("Tdma", value))
            {
              satmac = DynamicCast<TdmaSatmac> (value.GetObject ());
            }
          if (satmac)
            {
              satmac->NotifyConflictDetected (txTime, senderNode);
            }
        }
      return true;
    }

  return false;
}

bool
GlobalPacketDropController::DetectConflict (Ptr<MobilityModel> senderMobility, std::string deviceType)
{
  for (const auto& entry : m_registeredSends)
    {
      Time entrySlotStart = entry.first - NanoSeconds (entry.first.GetNanoSeconds () % m_slotDuration.GetNanoSeconds ());
      Time currentSlotStart = Simulator::Now () - NanoSeconds (Simulator::Now ().GetNanoSeconds () % m_slotDuration.GetNanoSeconds ());
      if (entrySlotStart != currentSlotStart)
        {
          continue;
        }

      if (entry.second.deviceType != deviceType)
        {
          double distance = senderMobility->GetDistanceFrom (entry.second.sender->GetMobility ());
          if (distance < 158.0 && distance > 0 && deviceType == "csma")
            {
              return true;
            }
        }
    }
  return false;
}

void
GlobalPacketDropController::CleanOldEntries (Time txTime)
{
  if ((txTime - m_currentSlotStart).GetNanoSeconds () >= m_slotDuration.GetNanoSeconds ())
    {
      m_registeredSends.clear ();
      m_currentSlotStart = txTime - NanoSeconds (txTime.GetNanoSeconds () % m_slotDuration.GetNanoSeconds ());
    }
}

uint32_t
GlobalPacketDropController::GetDropCount ()
{
  return m_dropCount;
}

} // namespace ns3
