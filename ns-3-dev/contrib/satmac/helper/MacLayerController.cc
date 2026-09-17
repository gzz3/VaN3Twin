#include "MacLayerController.h"

#include "ns3/AperiodicTag.h"
#include "ns3/bsm-timetag.h"
#include "ns3/log.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/pointer.h"
#include "ns3/random-variable-stream.h"
#include "ns3/simulator.h"
#include "ns3/tdma-satmac.h"
#include "ns3/txop.h"
#include "ns3/wifi-mac.h"
#include "ns3/wifi-mac-queue.h"
#include "ns3/wifi-mac-queue-item.h"

namespace ns3 {

static uint64_t g_tdmaToCsmaAperiodicTransferCount = 0;

NS_LOG_COMPONENT_DEFINE ("MacLayerController");
NS_OBJECT_ENSURE_REGISTERED (MacLayerController);

TypeId
MacLayerController::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::MacLayerController")
    .SetParent<Object> ()
    .SetGroupName ("Satmac")
    .AddConstructor<MacLayerController> ()
    .AddAttribute ("TDMADevice",
                   "The TDMA device associated with this controller.",
                   PointerValue (),
                   MakePointerAccessor (&MacLayerController::m_tdmaDevice),
                   MakePointerChecker<WifiNetDevice> ())
    .AddAttribute ("CSMADevice",
                   "The CSMA device associated with this controller.",
                   PointerValue (),
                   MakePointerAccessor (&MacLayerController::m_csmaDevice),
                   MakePointerChecker<WifiNetDevice> ())
    .AddAttribute ("CurrentDevice",
                   "The currently active device.",
                   PointerValue (),
                   MakePointerAccessor (&MacLayerController::m_currentDevice),
                   MakePointerChecker<WifiNetDevice> ());
  return tid;
}

MacLayerController::MacLayerController ()
  : m_tdmaDevice (0),
    m_csmaDevice (0),
    m_currentDevice (0),
    m_node (0),
    m_transferDelayRv (CreateObject<UniformRandomVariable> ())
{
}

void
MacLayerController::ResetDebugCounters (void)
{
  g_tdmaToCsmaAperiodicTransferCount = 0;
}

uint64_t
MacLayerController::GetTdmaToCsmaAperiodicTransferCount (void)
{
  return g_tdmaToCsmaAperiodicTransferCount;
}

void
MacLayerController::Initialize (Ptr<WifiNetDevice> tdmaDevice,
                                Ptr<WifiNetDevice> csmaDevice,
                                Ptr<Node> node)
{
  m_tdmaDevice = tdmaDevice;
  m_csmaDevice = csmaDevice;
  m_currentDevice = tdmaDevice;
  m_node = node;
  EnableDevice (m_tdmaDevice);
  DisableDevice (m_csmaDevice);
}

void
MacLayerController::SwitchToDevice (Ptr<WifiNetDevice> device)
{
  if (device == 0 || m_currentDevice == device)
    {
      return;
    }

  TransferPackets (m_currentDevice, device);
  DisableDevice (m_currentDevice);
  EnableDevice (device);
  m_currentDevice = device;
  NS_LOG_INFO ("Switched to device " << device);
}

void
MacLayerController::CheckAndSwitch ()
{
  SwitchToDevice (SomeMacLayerCondition () ? m_csmaDevice : m_tdmaDevice);
}

void
MacLayerController::ScheduleDeviceCheck (Time interval)
{
  Simulator::Schedule (interval, &MacLayerController::CheckAndSwitch, this);
}

Ptr<WifiNetDevice>
MacLayerController::GetTdmaDevice () const
{
  return m_tdmaDevice;
}

Ptr<WifiNetDevice>
MacLayerController::GetCsmaDevice () const
{
  return m_csmaDevice;
}

Ptr<Node>
MacLayerController::GetNodePtr () const
{
  return m_node;
}

Ptr<WifiNetDevice>
MacLayerController::GetCurrentDevice () const
{
  return m_currentDevice;
}

void
MacLayerController::EnableDevice (Ptr<WifiNetDevice> device)
{
  if (device)
    {
      device->SetSendEnabled (true);
    }
}

void
MacLayerController::DisableDevice (Ptr<WifiNetDevice> device)
{
  if (device)
    {
      device->SetSendEnabled (false);
    }
}

void
MacLayerController::TransferPackets (Ptr<WifiNetDevice> fromDevice, Ptr<WifiNetDevice> toDevice)
{
  Ptr<OcbWifiMac> fromMac = fromDevice ? DynamicCast<OcbWifiMac> (fromDevice->GetMac ()) : nullptr;
  Ptr<OcbWifiMac> toMac = toDevice ? DynamicCast<OcbWifiMac> (toDevice->GetMac ()) : nullptr;
  if (fromMac == 0 || toMac == 0)
    {
      return;
    }

  AperiodicTag aperiodicTag;

  if (fromDevice == m_tdmaDevice)
    {
      Ptr<TdmaSatmac> satmac = DynamicCast<TdmaSatmac> (fromMac->GetTdmaObject ());
      if (satmac == 0)
        {
          return;
        }

      Ptr<TdmaMacQueue> tdmaQueue = satmac->GetTdmaQueue ();
      std::vector<std::pair<Ptr<const Packet>, WifiMacHeader>> keepInTdma;
      uint64_t transferredCount = 0;

      while (!tdmaQueue->IsEmpty ())
        {
          WifiMacHeader header;
          Ptr<const Packet> packet = tdmaQueue->Dequeue (&header);
          BsmTimeTag timeTag;
          const bool hasTimeTag = packet && packet->PeekPacketTag (timeTag);
          const bool isAperiodic = packet && packet->PeekPacketTag (aperiodicTag);
          uint32_t deltaUs = 0;
          if (hasTimeTag)
            {
              deltaUs = Simulator::Now ().GetMicroSeconds () - timeTag.getSendingTimeUs ();
              if (deltaUs < 100000 && isAperiodic)
                {
                  Time randomDelay = GetRandomTimeDelay ();
                  NS_LOG_DEBUG ("[TransferPackets] tdma->csma node=" << m_node->GetId ()
                                << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                                << " deltaUs=" << deltaUs
                                << " randomDelayUs=" << randomDelay.GetMicroSeconds ()
                                << " packetSize=" << packet->GetSize ());
                  /*std::cout << "[APER-XFER-TDMA2CSMA] node=" << m_node->GetId ()
                            << " now=" << Simulator::Now ().GetMilliSeconds ()
                            << "ms deltaUs=" << deltaUs
                            << " randomDelayUs=" << randomDelay.GetMicroSeconds ()
                            << std::endl;*/
                  Simulator::Schedule (randomDelay,
                                       &OcbWifiMac::Enqueue,
                                       toMac,
                                       packet->Copy (),
                                       header.GetAddr1 ());
                  transferredCount++;
                  continue;
                }
            }
          if (hasTimeTag && deltaUs < 100000)
            {
              keepInTdma.push_back (std::make_pair (packet, header));
            }
        }

      for (auto const& item : keepInTdma)
        {
          fromMac->Enqueue (item.first->Copy (), item.second.GetAddr1 ());
        }
      g_tdmaToCsmaAperiodicTransferCount += transferredCount;
      return;
    }

  Ptr<Txop> txop = fromMac->GetTxopObject ();
  if (txop == 0)
    {
      return;
    }

  Ptr<WifiMacQueue> txopQueue = txop->GetWifiMacQueue ();
  std::vector<Ptr<WifiMacQueueItem>> keepInCsma;
  while (!txopQueue->IsEmpty ())
    {
      Ptr<WifiMacQueueItem> item = txopQueue->Dequeue ();
      if (item == 0)
        {
          break;
        }
      Ptr<const Packet> packet = item->GetPacket ();
      if (packet && packet->PeekPacketTag (aperiodicTag))
        {
          toMac->Enqueue (packet->Copy (), item->GetHeader ().GetAddr1 ());
        }
      else
        {
          keepInCsma.push_back (item);
        }
    }

  for (auto const& item : keepInCsma)
    {
      txopQueue->Enqueue (item);
    }
}

bool
MacLayerController::SomeMacLayerCondition ()
{
  return false;
}

void
MacLayerController::TransBsmPacket (Ptr<const Packet> pkt, WifiMacHeader hdr)
{
  if (m_currentDevice == m_csmaDevice && m_tdmaDevice)
    {
      Ptr<OcbWifiMac> tdmaMac = DynamicCast<OcbWifiMac> (m_tdmaDevice->GetMac ());
      Ptr<TdmaSatmac> satmac =
          tdmaMac ? DynamicCast<TdmaSatmac> (tdmaMac->GetTdmaObject ()) : nullptr;
      if (satmac)
        {
          satmac->GetTdmaQueue ()->Enqueue (pkt, hdr);
        }
    }
}

Time
MacLayerController::GetRandomTimeDelay ()
{
  uint32_t maxDelayNs = 30000;
  NS_ASSERT (m_transferDelayRv != 0);
  return NanoSeconds (m_transferDelayRv->GetInteger (0, maxDelayNs));
}

} // namespace ns3
