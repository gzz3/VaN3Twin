/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "ns3/carla-module.h"
#include "ns3/cooperativePerception-helper.h"
#include "ns3/cooperativePerception.h"
#include "ns3/command-line.h"
#include "ns3/core-module.h"
#include "ns3/gn-utils.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/packet-socket-helper.h"
#include "ns3/wave-module.h"

#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("AutomotiveTwoNodeTdmaCpmDemo");

namespace
{


void
PrintNodeDeviceInfo (Ptr<Node> node, const std::string& prefix)
{
  std::cout << prefix << " nodeId=" << node->GetId ()
            << " nDevices=" << node->GetNDevices () << std::endl;

  for (uint32_t i = 0; i < node->GetNDevices (); ++i)
    {
      Ptr<NetDevice> dev = node->GetDevice (i);
      std::cout << "  deviceIndex=" << i
                << " ifIndex=" << dev->GetIfIndex ()
                << " type=" << dev->GetInstanceTypeId ().GetName ()
                << " mac=" << dev->GetAddress ()
                << std::endl;
    }
}

void
TraceGnRx (Ptr<NetDevice> device,
           Ptr<const Packet> packet,
           uint16_t protocol,
           const Address& from,
           const Address& to,
           NetDevice::PacketType packetType)
{
  const bool fromIsMac48 = Mac48Address::IsMatchingType (from);
  const bool toIsMac48 = Mac48Address::IsMatchingType (to);

  std::cout << "[" << Simulator::Now ().GetSeconds () << "s] "
            << "GN TRACE node=" << device->GetNode ()->GetId ()
            << " devIndex=" << device->GetIfIndex ()
            << " protocol=0x" << std::hex << protocol << std::dec
            << " pktType=" << packetType
            << " size=" << packet->GetSize ()
            << std::endl;
}

void
AttachGnTrace (Ptr<Node> node)
{
  node->RegisterProtocolHandler (MakeCallback (&TraceGnRx),
                                 GN_ETHERTYPE,
                                 nullptr,
                                 true);
}

} // namespace

int
main (int argc, char* argv[])
{
  std::string carlaOpenCdaConfig = "CARLA-OpenCDA.conf";
  std::string opencdaConfig = "ms_van3t_example_ml_10cav";
  std::string carlaHost = "localhost";
  std::string carlaPort = "2000";
  std::string carlaUser = "username";
  std::string carlaPassword = "password";
  std::string opencdaHost = "localhost";
  std::string opencdaUser = "username";
  int opencdaCiPort = 1337;
  int tmPort = 8000;
  bool carlaGui = true;
  bool carlaManual = false;
  bool opencdaManual = false;
  bool applyMl = true;
  bool realtime = false;
  bool visualizeSensor = false;
  double simTime = 6.0;
  double txPowerDbm = 23.0;
  double carlaStartupDelay = 20.0;
  double postReadyDelay = 5.0;
  int carlaGpu = 0;
  int openCdaGpu = 0;
  uint32_t nodeCounter = 0;

  CommandLine cmd (__FILE__);
  cmd.AddValue ("simTime", "Simulation time in seconds", simTime);
  cmd.AddValue ("txPower", "Transmit power in dBm", txPowerDbm);
  cmd.AddValue ("opencda-config", "OpenCDA scenario config name", opencdaConfig);
  cmd.AddValue ("carla-opencda-conf", "Path to CARLA-OpenCDA.conf", carlaOpenCdaConfig);
  cmd.AddValue ("carla-host", "CARLA host", carlaHost);
  cmd.AddValue ("carla-port", "CARLA port", carlaPort);
  cmd.AddValue ("carla-user", "CARLA user", carlaUser);
  cmd.AddValue ("carla-password", "CARLA password", carlaPassword);
  cmd.AddValue ("opencda-host", "OpenCDA host", opencdaHost);
  cmd.AddValue ("opencda-user", "OpenCDA user", opencdaUser);
  cmd.AddValue ("opencdaCI-port", "OpenCDA gRPC port", opencdaCiPort);
  cmd.AddValue ("tm-port", "CARLA traffic manager port", tmPort);
  cmd.AddValue ("carla-gui", "Enable CARLA GUI", carlaGui);
  cmd.AddValue ("carla-manual", "Start CARLA manually", carlaManual);
  cmd.AddValue ("opencda-manual", "Start OpenCDA manually", opencdaManual);
  cmd.AddValue ("applyMl", "Enable ML perception in OpenCDA", applyMl);
  cmd.AddValue ("realtime", "Use realtime scheduler", realtime);
  cmd.AddValue ("visualizeSensor", "Visualize OpenCDA sensor from ns-3 side", visualizeSensor);
  cmd.AddValue ("carlaStartupDelay", "Seconds to wait after launching CARLA", carlaStartupDelay);
  cmd.AddValue ("postReadyDelay", "Seconds to wait after gRPC READY", postReadyDelay);
  cmd.AddValue ("carlaGpu", "CARLA GPU id", carlaGpu);
  cmd.AddValue ("openCdaGpu", "OpenCDA GPU id", openCdaGpu);
  cmd.Parse (argc, argv);

  if (realtime)
    {
      GlobalValue::Bind ("SimulatorImplementationType", StringValue ("ns3::RealtimeSimulatorImpl"));
    }

  std::string openCdaHome;
  std::string carlaHome;
  std::string pythonInterpreter;

  std::ifstream configFile (carlaOpenCdaConfig);
  if (!configFile)
    {
      NS_FATAL_ERROR ("Cannot open CARLA/OpenCDA config file: " << carlaOpenCdaConfig);
    }

  std::string line;
  std::unordered_map<std::string, std::string*> configMap = {
      {"OpenCDA_HOME", &openCdaHome},
      {"CARLA_HOME", &carlaHome},
      {"Python_Interpreter", &pythonInterpreter}};

  while (std::getline (configFile, line))
    {
      std::istringstream lineStream (line);
      std::string key;
      std::string value;
      if (std::getline (lineStream, key, '=') && std::getline (lineStream, value))
        {
          auto it = configMap.find (key);
          if (it != configMap.end ())
            {
              *(it->second) = value;
            }
        }
    }

  for (const auto& entry : configMap)
    {
      if (entry.second->empty ())
        {
          NS_FATAL_ERROR ("Missing value for " << entry.first << " in " << carlaOpenCdaConfig);
        }
    }

  NodeContainer nodes;
  nodes.Create (26);  // 10 CAVs + 16 background vehicles

  YansWifiPhyHelper wifiPhy;
  wifiPhy.Set ("TxPowerStart", DoubleValue (txPowerDbm));
  wifiPhy.Set ("TxPowerEnd", DoubleValue (txPowerDbm));
  wifiPhy.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11);
  YansWifiChannelHelper wifiChannel = YansWifiChannelHelper::Default ();
  wifiPhy.SetChannel (wifiChannel.Create ());

  NqosWaveMacHelper wifiMac = NqosWaveMacHelper::Default ();
  Wifi80211pHelper wifi80211p = Wifi80211pHelper::Default ();
  wifi80211p.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                      "DataMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                      "ControlMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                      "NonUnicastMode", StringValue ("OfdmRate12MbpsBW10MHz"));
  wifi80211p.Install (wifiPhy, wifiMac, nodes, 0);  // tdmaEnable=0, use CSMA

  PacketSocketHelper packetSocket;
  packetSocket.Install (nodes);

  MobilityHelper mobility;
  mobility.Install (nodes);

  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      PrintNodeDeviceInfo (nodes.Get (i), "Initial device layout");
      AttachGnTrace (nodes.Get (i));
    }

  Ptr<OpenCDAClient> opencdaClient = CreateObject<OpenCDAClient> ();
  opencdaClient->SetAttribute ("UpdateInterval", DoubleValue (0.05));
  opencdaClient->SetAttribute ("PenetrationRate", DoubleValue (1.0));
  opencdaClient->SetAttribute ("OpenCDA_config", StringValue (opencdaConfig));
  opencdaClient->SetAttribute ("OpenCDA_HOME", StringValue (openCdaHome));
  opencdaClient->SetAttribute ("CARLA_HOME", StringValue (carlaHome));
  opencdaClient->SetAttribute ("PythonInterpreter", StringValue (pythonInterpreter));
  opencdaClient->SetAttribute ("CARLAHost", StringValue (carlaHost));
  opencdaClient->SetAttribute ("CARLAPort", UintegerValue (std::atoi (carlaPort.c_str ())));
  opencdaClient->SetAttribute ("CARLAUser", StringValue (carlaUser));
  opencdaClient->SetAttribute ("CARLAPassword", StringValue (carlaPassword));
  opencdaClient->SetAttribute ("OpenCDACIHost", StringValue (opencdaHost));
  opencdaClient->SetAttribute ("OpenCDACIUser", StringValue (opencdaUser));
  opencdaClient->SetAttribute ("OpenCDACIPassword", StringValue (carlaPassword));
  opencdaClient->SetAttribute ("OpenCDACIPort", UintegerValue (opencdaCiPort));
  opencdaClient->SetAttribute ("CARLATMPort", UintegerValue (tmPort));
  opencdaClient->SetAttribute ("CARLAGUI", BooleanValue (carlaGui));
  opencdaClient->SetAttribute ("CARLAManual", BooleanValue (carlaManual));
  opencdaClient->SetAttribute ("OpenCDAManual", BooleanValue (opencdaManual));
  opencdaClient->SetAttribute ("CARLAGPU", UintegerValue (carlaGpu));
  opencdaClient->SetAttribute ("OpenCDAGPU", UintegerValue (openCdaGpu));
  opencdaClient->SetAttribute ("ApplyML", BooleanValue (applyMl));

  cooperativePerceptionHelper cpHelper;
  cpHelper.SetAttribute ("OpenCDAClient", PointerValue (opencdaClient));
  cpHelper.SetAttribute ("RealTime", BooleanValue (realtime));
  cpHelper.SetAttribute ("PrintSummary", BooleanValue (true));
  cpHelper.SetAttribute ("Model", StringValue ("80211p"));
  cpHelper.SetAttribute ("SendCAM", BooleanValue (false));
  cpHelper.SetAttribute ("VisualizeSensor", BooleanValue (visualizeSensor));

  STARTUP_OPENCDA_FCN includeNode = [&] (std::string vehicleId) -> Ptr<Node> {
    if (nodeCounter >= nodes.GetN ())
      {
        std::cout << "No free ns-3 node left for CARLA actor " << vehicleId << std::endl;
        return nullptr;
      }

    Ptr<Node> node = nodes.Get (nodeCounter);
    ++nodeCounter;

    std::cout << "Binding CARLA actor " << vehicleId
              << " to ns-3 node " << node->GetId () << std::endl;
    PrintNodeDeviceInfo (node, "Before app install");

    ApplicationContainer apps = cpHelper.Install (node);
    apps.Start (Seconds (0.0));
    apps.Stop (Seconds (simTime) - Simulator::Now () - Seconds (0.1));
    return node;
  };

  SHUTDOWN_OPENCDA_FCN excludeNode = [] (Ptr<Node> node, std::string vehicleId) {
    Ptr<cooperativePerception> app =
        node && node->GetNApplications () > 0
            ? node->GetApplication (0)->GetObject<cooperativePerception> ()
            : nullptr;
    if (app)
      {
        app->StopApplicationNow ();
      }

    Ptr<ConstantPositionMobilityModel> mob = node ? node->GetObject<ConstantPositionMobilityModel> () : nullptr;
    if (mob)
      {
        mob->SetPosition (Vector (-1000.0, 320.0, 250.0));
      }

    std::cout << "Released CARLA actor " << vehicleId
              << " from ns-3 node " << (node ? std::to_string (node->GetId ()) : "null")
              << std::endl;
  };

  std::cout << "10-CAV automotive CPM over 802.11p CSMA demo starting" << std::endl;
  std::cout << "Mode=CARLA, CPM source=official cooperativePerception, bearer=802.11p CSMA/CA"
            << std::endl;
  std::cout << "OpenCDA config=" << opencdaConfig
            << ", simTime=" << simTime
            << " s" << std::endl;

  opencdaClient->startCarlaAdapter (includeNode, excludeNode);

  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();
  Simulator::Destroy ();

  opencdaClient->stopSimulation ();
  return 0;
}
