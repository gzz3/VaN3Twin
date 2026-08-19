
/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/wave-module.h"
#include "ns3/wifi-80211p-helper.h"
#include "ns3/wave-mac-helper.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/tdma-satmac.h"

#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("SatmacPerceptionMinimalDemo");

namespace
{

void
OnPerceptionRead (int nodeId, Time now)
{
  std::cout << "[READ] t=" << now.GetMilliSeconds ()
            << " ms node=" << nodeId
            << " perception data callback triggered" << std::endl;
}

Ptr<TdmaSatmac>
GetSatmac (Ptr<Node> node)
{
  Ptr<WifiNetDevice> wifi = DynamicCast<WifiNetDevice> (node->GetDevice (0));
  Ptr<OcbWifiMac> mac = wifi ? DynamicCast<OcbWifiMac> (wifi->GetMac ()) : nullptr;
  return mac ? DynamicCast<TdmaSatmac> (mac->GetTdmaObject ()) : nullptr;
}

void
TriggerPerception (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      std::cout << "[DEMO] node=" << nodeId << " no SATMAC object" << std::endl;
      return;
    }

  std::cout << "[DEMO] t=" << Simulator::Now ().GetMilliSeconds ()
            << " ms node=" << nodeId << " request perception" << std::endl;
  bool accepted = satmac->RequestPerception ();

  std::cout << "[DEMO] t=" << Simulator::Now ().GetMilliSeconds ()
            << " ms node=" << nodeId
            << " requestResult=" << (accepted ? "accepted" : "rejected")
            << " queueDepth=" << satmac->GetPerceptionQueueDepth ()
            << std::endl;
}

void
PrintPerceptionStats (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      return;
    }

  std::cout << "[STATE] t=" << Simulator::Now ().GetMilliSeconds ()
            << " ms node=" << nodeId
            << " requests=" << satmac->GetPerceptionRequestCount ()
            << " accepted=" << satmac->GetPerceptionAcceptCount ()
            << " executed=" << satmac->GetPerceptionExecuteCount ()
            << " queueDepth=" << satmac->GetPerceptionQueueDepth ()
            << " droppedFull=" << satmac->GetPerceptionDropQueueFullCount ()
            << " droppedTimeout=" << satmac->GetPerceptionDropTimeoutCount ()
            << std::endl;
}

} // namespace

int
main (int argc, char* argv[])
{
  double simTime = 0.2;
  uint32_t slotTimeUs = 1000;

  CommandLine cmd;
  cmd.AddValue ("simTime", "Simulation time in seconds", simTime);
  cmd.AddValue ("slotTimeUs", "TDMA slot duration in microseconds", slotTimeUs);
  cmd.Parse (argc, argv);

  NodeContainer nodes;
  nodes.Create (3);

  MobilityHelper mobility;
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (nodes);

  YansWifiChannelHelper channelHelper = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper phy;
  phy.SetChannel (channelHelper.Create ());
  phy.Set ("TxPowerStart", DoubleValue (23.0));
  phy.Set ("TxPowerEnd", DoubleValue (23.0));

  NqosWaveMacHelper mac = NqosWaveMacHelper::Default ();
  Wifi80211pHelper wifi = Wifi80211pHelper::Default ();
  wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                "DataMode", StringValue ("OfdmRate6MbpsBW10MHz"),
                                "ControlMode", StringValue ("OfdmRate6MbpsBW10MHz"),
                                "NonUnicastMode", StringValue ("OfdmRate6MbpsBW10MHz"));

  NetDeviceContainer devices = wifi.Install (phy, mac, nodes, 1);

  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      Ptr<WifiNetDevice> wifiDev = DynamicCast<WifiNetDevice> (devices.Get (i));
      Ptr<OcbWifiMac> ocbMac = wifiDev ? DynamicCast<OcbWifiMac> (wifiDev->GetMac ()) : nullptr;
      Ptr<TdmaSatmac> satmac =
        ocbMac ? DynamicCast<TdmaSatmac> (ocbMac->GetTdmaObject ()) : nullptr;
      if (!satmac)
        {
          std::cout << "[INIT] node=" << i << " failed to get SATMAC" << std::endl;
          continue;
        }

      satmac->SetGlobalSti (static_cast<int> (i) + 1);
      satmac->SetSlotTime (MicroSeconds (slotTimeUs));
      satmac->SetFrameLen (16);
      satmac->SetPerceptionReadCallback (MakeCallback (&OnPerceptionRead));
      satmac->setNodePtr (nodes.Get (i));

      std::cout << "[INIT] node=" << (i + 1)
                << " satmacReady=1 frameLen=" << satmac->GetFrameLen ()
                << " slotTimeUs=" << slotTimeUs << std::endl;
    }

  // Keep node 0 unused because the current H-SATMAC slot handler returns early for ns-3 node id 0.
  Ptr<TdmaSatmac> satmac1 = GetSatmac (nodes.Get (1));
  Ptr<TdmaSatmac> satmac2 = GetSatmac (nodes.Get (2));

  Simulator::Schedule (MilliSeconds (5), &TriggerPerception, satmac1, 1);
  Simulator::Schedule (MilliSeconds (60), &TriggerPerception, satmac2, 2);
  Simulator::Schedule (MilliSeconds (10), &PrintPerceptionStats, satmac1, 1);
  Simulator::Schedule (MilliSeconds (10), &PrintPerceptionStats, satmac2, 2);
  Simulator::Schedule (MilliSeconds (70), &PrintPerceptionStats, satmac1, 1);
  Simulator::Schedule (MilliSeconds (70), &PrintPerceptionStats, satmac2, 2);

  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();
  Simulator::Destroy ();
  return 0;
}
