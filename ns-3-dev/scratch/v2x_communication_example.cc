/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
  This software was developed at the National Institute of Standards and
  Technology by employees of the Federal Government in the course of
  their official duties. Pursuant to titleElement 17 Section 105 of the United
  States Code this software is not subject to copyright protection and
  is in the public domain.
  NIST assumes no responsibility whatsoever for its use by other parties,
  and makes no guarantees, expressed or implied, about its quality,
  reliability, or any other characteristic.

  We would appreciate acknowledgement if the software is used.

  NIST ALLOWS FREE USE OF THIS SOFTWARE IN ITS "AS IS" CONDITION AND
  DISCLAIM ANY LIABILITY OF ANY KIND FOR ANY DAMAGES WHATSOEVER RESULTING
  FROM THE USE OF THIS SOFTWARE.

 * Modified by: Fabian Eckermann <fabian.eckermann@udo.edu> (CNI)
 *              Moritz Kahlert <moritz.kahlert@udo.edu> (CNI)
 */

// Keep the current TDMA baseline independent from the unfinished sensing and
// aperiodic/CSMA experiments.  Set this to 0 only when the hybrid experiment is
// ready to be brought back and audited separately.
#define ISAC_PURE_TDMA_BASELINE 0

#if ISAC_PURE_TDMA_BASELINE

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/tdma-satmac.h"
#include "ns3/wave-mac-helper.h"
#include "ns3/wifi-80211p-helper.h"
#include "ns3/wifi-module.h"

#include <iomanip>
#include <iostream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("V2xPureTdmaBaseline");

namespace
{

struct BaselineCounters
{
  std::vector<uint32_t> appTx;
  std::vector<uint32_t> appTxFailed;
  std::vector<uint32_t> appRx;
  std::vector<std::vector<uint32_t>> linkRx;
  std::vector<uint32_t> phyDataTxBegin;
  std::vector<uint32_t> phyDataTxEnd;
  std::vector<uint32_t> phyFiTxBegin;
  std::vector<uint32_t> phyTxDrop;
  std::vector<std::vector<int64_t>> dataTxBeginUs;
};

NodeContainer g_vehicles;
NetDeviceContainer g_tdmaDevices;
Ipv4InterfaceContainer g_tdmaInterfaces;
std::vector<Ptr<Socket>> g_sockets;
BaselineCounters g_counters;
uint32_t g_packetSize = 200;
uint32_t g_packetCount = 10;
Time g_packetInterval = MilliSeconds (100);

int32_t
FindVehicleByAddress (Ipv4Address address)
{
  for (uint32_t i = 0; i < g_tdmaInterfaces.GetN (); ++i)
    {
      if (g_tdmaInterfaces.GetAddress (i) == address)
        {
          return static_cast<int32_t> (i);
        }
    }
  return -1;
}

void
ReceiveBaselinePacket (uint32_t receiver, Ptr<Socket> socket)
{
  Address sourceAddress;
  Ptr<Packet> packet;
  while ((packet = socket->RecvFrom (sourceAddress)))
    {
      if (!InetSocketAddress::IsMatchingType (sourceAddress))
        {
          continue;
        }

      Ipv4Address source = InetSocketAddress::ConvertFrom (sourceAddress).GetIpv4 ();
      int32_t sender = FindVehicleByAddress (source);
      if (sender < 0 || static_cast<uint32_t> (sender) == receiver)
        {
          continue;
        }

      g_counters.appRx[receiver]++;
      g_counters.linkRx[receiver][static_cast<uint32_t> (sender)]++;
    }
}

void
SendBaselinePacket (uint32_t sender, uint32_t sequence)
{
  Ptr<Packet> packet = Create<Packet> (g_packetSize);
  int sent = g_sockets[sender]->Send (packet);
  if (sent == static_cast<int> (g_packetSize))
    {
      g_counters.appTx[sender]++;
    }
  else
    {
      g_counters.appTxFailed[sender]++;
    }

  if (sequence + 1 < g_packetCount)
    {
      Simulator::Schedule (g_packetInterval,
                           &SendBaselinePacket,
                           sender,
                           sequence + 1);
    }
}

bool
IsFrameType (Ptr<const Packet> packet, bool data)
{
  Ptr<Packet> copy = packet->Copy ();
  WifiMacHeader header;
  if (copy->RemoveHeader (header) == 0)
    {
      return false;
    }
  return data ? header.IsData () : header.IsSatmacData ();
}

void
PhyTxBegin (uint32_t sender, Ptr<const Packet> packet, double txPowerW)
{
  (void) txPowerW;
  if (IsFrameType (packet, true))
    {
      g_counters.phyDataTxBegin[sender]++;
      g_counters.dataTxBeginUs[sender].push_back (
        Simulator::Now ().GetMicroSeconds ());
    }
  else if (IsFrameType (packet, false))
    {
      g_counters.phyFiTxBegin[sender]++;
    }
}

void
PhyTxEnd (uint32_t sender, Ptr<const Packet> packet)
{
  if (IsFrameType (packet, true))
    {
      g_counters.phyDataTxEnd[sender]++;
    }
}

void
PhyTxDrop (uint32_t sender, Ptr<const Packet> packet)
{
  (void) packet;
  g_counters.phyTxDrop[sender]++;
}

void
InitializeCounters (uint32_t nodeCount)
{
  g_counters.appTx.assign (nodeCount, 0);
  g_counters.appTxFailed.assign (nodeCount, 0);
  g_counters.appRx.assign (nodeCount, 0);
  g_counters.linkRx.assign (nodeCount, std::vector<uint32_t> (nodeCount, 0));
  g_counters.phyDataTxBegin.assign (nodeCount, 0);
  g_counters.phyDataTxEnd.assign (nodeCount, 0);
  g_counters.phyFiTxBegin.assign (nodeCount, 0);
  g_counters.phyTxDrop.assign (nodeCount, 0);
  g_counters.dataTxBeginUs.assign (nodeCount, std::vector<int64_t> ());
}

bool
PrintAndCheckResults ()
{
  const uint32_t nodeCount = g_vehicles.GetN ();
  const uint32_t expectedTx = nodeCount * g_packetCount;
  const uint32_t expectedRx = expectedTx * (nodeCount - 1);
  uint32_t totalTx = 0;
  uint32_t totalTxFailed = 0;
  uint32_t totalRx = 0;
  uint32_t totalPhyDataBegin = 0;
  uint32_t totalPhyDataEnd = 0;
  uint32_t totalPhyDrop = 0;
  bool linksComplete = true;

  std::cout << "\n=== PURE TDMA BASELINE RESULT ===\n";
  for (uint32_t i = 0; i < nodeCount; ++i)
    {
      Ptr<MobilityModel> mobility = g_vehicles.Get (i)->GetObject<MobilityModel> ();
      Vector position = mobility->GetPosition ();
      totalTx += g_counters.appTx[i];
      totalTxFailed += g_counters.appTxFailed[i];
      totalRx += g_counters.appRx[i];
      totalPhyDataBegin += g_counters.phyDataTxBegin[i];
      totalPhyDataEnd += g_counters.phyDataTxEnd[i];
      totalPhyDrop += g_counters.phyTxDrop[i];

      std::cout << "vehicle=" << i
                << " ns3NodeId=" << g_vehicles.Get (i)->GetId ()
                << " position=(" << position.x << "," << position.y << ")"
                << " appTx=" << g_counters.appTx[i]
                << " appRx=" << g_counters.appRx[i]
                << " phyDataTx=" << g_counters.phyDataTxBegin[i]
                << " phyFiTx=" << g_counters.phyFiTxBegin[i]
                << " phyTxDrop=" << g_counters.phyTxDrop[i]
                << " dataTxBeginUs=";
      for (int64_t timeUs : g_counters.dataTxBeginUs[i])
        {
          std::cout << timeUs << ",";
        }
      std::cout << std::endl;
    }

  std::cout << "\nBroadcast receive matrix (row=receiver, column=sender):\n";
  for (uint32_t receiver = 0; receiver < nodeCount; ++receiver)
    {
      std::cout << "rx" << receiver << ":";
      for (uint32_t sender = 0; sender < nodeCount; ++sender)
        {
          std::cout << " " << g_counters.linkRx[receiver][sender];
          if (receiver != sender &&
              g_counters.linkRx[receiver][sender] != g_packetCount)
            {
              linksComplete = false;
            }
        }
      std::cout << std::endl;
    }

  double deliveryRatio = expectedRx > 0
                           ? static_cast<double> (totalRx) / expectedRx
                           : 0.0;
  bool passed = totalTx == expectedTx &&
                totalTxFailed == 0 &&
                totalRx == expectedRx &&
                totalPhyDataBegin == expectedTx &&
                totalPhyDataEnd == expectedTx &&
                totalPhyDrop == 0 &&
                linksComplete;

  std::cout << std::fixed << std::setprecision (3)
            << "summary: appTx=" << totalTx << "/" << expectedTx
            << " appRx=" << totalRx << "/" << expectedRx
            << " deliveryRatio=" << deliveryRatio
            << " phyDataBegin/End=" << totalPhyDataBegin << "/" << totalPhyDataEnd
            << " appTxFailed=" << totalTxFailed
            << " phyTxDrop=" << totalPhyDrop
            << std::endl;
  std::cout << "TDMA_BASELINE_" << (passed ? "PASS" : "FAIL") << std::endl;
  return passed;
}

} // namespace

int
main (int argc, char* argv[])
{
  bool testMode = true;
  double simulationTime = 2.0;
  uint32_t nodeCount = 3;
  uint32_t slotTimeUs = 1000;
  uint32_t frameLength = 64;
  double trafficStart = 0.5;
  double intervalMs = 100.0;
  bool enablePcap = false;

  CommandLine cmd;
  cmd.AddValue ("test", "Run the isolated pure-TDMA baseline", testMode);
  cmd.AddValue ("time", "Simulation time in seconds", simulationTime);
  cmd.AddValue ("node", "Number of TDMA vehicles (this baseline requires 3)", nodeCount);
  cmd.AddValue ("slottime", "TDMA slot duration in microseconds", slotTimeUs);
  cmd.AddValue ("FrameLen", "Fixed TDMA frame length in slots", frameLength);
  cmd.AddValue ("packetSize", "Periodic broadcast payload size in bytes", g_packetSize);
  cmd.AddValue ("packetCount", "Periodic broadcasts sent by each vehicle", g_packetCount);
  cmd.AddValue ("intervalMs", "Periodic broadcast interval in milliseconds", intervalMs);
  cmd.AddValue ("trafficStart", "Traffic start time in seconds", trafficStart);
  cmd.AddValue ("pcap", "Write tdma-baseline pcap files", enablePcap);
  cmd.Parse (argc, argv);

  NS_ABORT_MSG_IF (!testMode,
                   "This entry currently compiles only the isolated pure-TDMA test path");
  NS_ABORT_MSG_IF (nodeCount != 3,
                   "The 50m x 50m baseline is intentionally fixed to exactly 3 vehicles");
  NS_ABORT_MSG_IF (g_packetCount == 0 || g_packetSize == 0,
                   "packetCount and packetSize must be positive");
  g_packetInterval = MilliSeconds (intervalMs);
  Time lastPacketTime = Seconds (trafficStart) +
                        g_packetInterval * (g_packetCount - 1);
  NS_ABORT_MSG_IF (lastPacketTime + MilliSeconds (200) >= Seconds (simulationTime),
                   "Increase --time so queued TDMA packets have time to finish");

  RngSeedManager::SetSeed (13);
  RngSeedManager::SetRun (1);
  InitializeCounters (nodeCount);

  g_vehicles.Create (nodeCount);

  MobilityHelper mobility;
  Ptr<ListPositionAllocator> positions = CreateObject<ListPositionAllocator> ();
  positions->Add (Vector (0.0, 0.0, 0.0));
  positions->Add (Vector (50.0, 0.0, 0.0));
  positions->Add (Vector (25.0, 25.0, 0.0));
  mobility.SetPositionAllocator (positions);
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (g_vehicles);

  YansWifiChannelHelper channel = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper phy;
  phy.SetChannel (channel.Create ());
  phy.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11);
  phy.Set ("TxPowerStart", DoubleValue (20.0));
  phy.Set ("TxPowerEnd", DoubleValue (20.0));
  phy.Set ("RxSensitivity", DoubleValue (-95.0));

  NqosWaveMacHelper mac = NqosWaveMacHelper::Default ();
  Wifi80211pHelper wifi = Wifi80211pHelper::Default ();
  wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                "DataMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                "ControlMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                "NonUnicastMode", StringValue ("OfdmRate12MbpsBW10MHz"));
  g_tdmaDevices = wifi.Install (phy, mac, g_vehicles, 1);

  for (uint32_t i = 0; i < nodeCount; ++i)
    {
      Ptr<WifiNetDevice> device = DynamicCast<WifiNetDevice> (g_tdmaDevices.Get (i));
      Ptr<OcbWifiMac> ocb = device ? DynamicCast<OcbWifiMac> (device->GetMac ()) : nullptr;
      Ptr<TdmaSatmac> satmac = ocb
                                ? DynamicCast<TdmaSatmac> (ocb->GetTdmaObject ())
                                : nullptr;
      NS_ABORT_MSG_IF (!satmac, "Failed to initialize SATMAC for vehicle " << i);
      satmac->SetGlobalSti (static_cast<int> (i) + 1);
      satmac->SetSlotTime (MicroSeconds (slotTimeUs));
      satmac->SetFrameLen (static_cast<int> (frameLength));
      satmac->SetAdjEnable (1);
      satmac->SetAdjFrameEnable (1);
      satmac->SetSlotGroupConfig (false, false, 0.0, 1.0);

      device->GetPhy ()->TraceConnectWithoutContext (
        "PhyTxBegin", MakeBoundCallback (&PhyTxBegin, i));
      device->GetPhy ()->TraceConnectWithoutContext (
        "PhyTxEnd", MakeBoundCallback (&PhyTxEnd, i));
      device->GetPhy ()->TraceConnectWithoutContext (
        "PhyTxDrop", MakeBoundCallback (&PhyTxDrop, i));
    }

  InternetStackHelper internet;
  internet.Install (g_vehicles);
  Ipv4AddressHelper ipv4;
  ipv4.SetBase ("10.1.0.0", "255.255.255.0");
  g_tdmaInterfaces = ipv4.Assign (g_tdmaDevices);

  const uint16_t port = 5000;
  TypeId udpFactory = TypeId::LookupByName ("ns3::UdpSocketFactory");
  g_sockets.resize (nodeCount);
  for (uint32_t i = 0; i < nodeCount; ++i)
    {
      Ptr<Socket> socket = Socket::CreateSocket (g_vehicles.Get (i), udpFactory);
      socket->BindToNetDevice (g_tdmaDevices.Get (i));
      NS_ABORT_MSG_IF (socket->Bind (InetSocketAddress (Ipv4Address::GetAny (), port)) < 0,
                       "Failed to bind UDP socket for vehicle " << i);
      socket->SetAllowBroadcast (true);
      NS_ABORT_MSG_IF (socket->Connect (
                         InetSocketAddress (Ipv4Address ("255.255.255.255"), port)) < 0,
                       "Failed to connect broadcast socket for vehicle " << i);
      socket->SetRecvCallback (MakeBoundCallback (&ReceiveBaselinePacket, i));
      g_sockets[i] = socket;
      Simulator::Schedule (Seconds (trafficStart), &SendBaselinePacket, i, 0);
    }

  if (enablePcap)
    {
      phy.EnablePcap ("tdma-baseline", g_tdmaDevices, true);
    }

  std::cout << "PURE_TDMA_TEST: vehicles=3 area=50m x 50m"
            << " slotTimeUs=" << slotTimeUs
            << " frameLength=" << frameLength
            << " packetSize=" << g_packetSize
            << " packetCountPerVehicle=" << g_packetCount
            << " intervalMs=" << intervalMs
            << " trafficStart=" << trafficStart
            << " simulationTime=" << simulationTime
            << std::endl;

  Simulator::Stop (Seconds (simulationTime));
  Simulator::Run ();
  bool passed = PrintAndCheckResults ();
  Simulator::Destroy ();
  return passed ? 0 : 2;
}

#else // ISAC_PURE_TDMA_BASELINE

#include "ns3/lte-helper.h"
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/ipv4-global-routing-helper.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/lte-module.h"
#include "ns3/applications-module.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/config-store.h"
#include "ns3/lte-hex-grid-enb-topology-helper.h"
#include <ns3/buildings-helper.h>
#include <ns3/cni-urbanmicrocell-propagation-loss-model.h>
#include <ns3/constant-position-mobility-model.h>
#include <ns3/spectrum-analyzer-helper.h>
#include <ns3/multi-model-spectrum-channel.h>
#include "ns3/ns2-mobility-helper.h"
#include <algorithm>
#include <chrono>
#include <cfloat>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>

#include "ns3/wifi-module.h"
#include "ns3/applications-module.h"
#include "ns3/itu-r-1411-los-propagation-loss-model.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/wifi-80211p-helper.h"
#include "ns3/wave-mac-helper.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/config-store-module.h"
#include "ns3/integer.h"
//#include "ns3/wave-bsm-helper.h"
#include "ns3/wave-helper.h"

#include "ns3/bsm-timetag.h"
#include "ns3/bsm-application.h"
#include "ns3/AperiodicTag.h"
#include "ns3/wave-bsm-helper.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/wifi-phy-state-helper.h"
#include "ns3/GeohashHelper.h"
#include "ns3/GlobalPacketDropController.h"
#include "ns3/MacLayerController.h"
#include "ns3/run_number.h"
#include "ns3/tdma-satmac.h"
#include "ns3/TxCounter.h"
#include "ns3/carla.grpc.pb.h"
#include "google/protobuf/empty.pb.h"
#include "grpcpp/grpcpp.h"

#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>

//--building=1 --buildingfile=/home/wu/workspace/ns-3_c-v2x-master/src/wave/examples/9gong/buildings.xml --tracefile=/home/wu/workspace/ns-3_c-v2x-master/src/wave/examples/9gong/9gong.ns2
//./waf --run "v2x_communication_example2 --numVeh=900 --building=0 --buildingfile=/home/wu/workspace/ns-3_c-v2x-master/src/wave/examples/newyork/buildings.xml --tracefile=/home/wu/workspace/ns-3_c-v2x-master/src/wave/examples/newyork/newyorkmobility.ns2"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("v2x_communication_mode_4");

// Output 
std::string simtime = "log_simtime_v2x.csv"; 
std::string deltatime_file_bsm = "log_deltatime_bsm.txt";
std::string deltatime_file_aper = "log_deltatime_aper.txt";
std::string lpfoutfile = "lpf-output.txt";
//std::string rx_data = "log_rx_data_v2x.csv";
//std::string tx_data = "log_tx_data_v2x.csv";
//std::string connections = "log_connections_v2x.csv";
//std::string positions = "log_positions_v2x.csv";

//Ptr<OutputStreamWrapper> log_connections;
Ptr<OutputStreamWrapper> log_simtime;
Ptr<OutputStreamWrapper> log_deltatime_bsm;
Ptr<OutputStreamWrapper> log_deltatime_aper;
//Ptr<OutputStreamWrapper> log_positions;
//Ptr<OutputStreamWrapper> log_rx_data;
//Ptr<OutputStreamWrapper> log_tx_data;

// Global variables
uint32_t ctr_totRx = 0; 	// Counter for total received packets
uint32_t ctr_totTx = 0; 	// Counter for total transmitted packets
uint16_t lenCam = 100;  // Length of CAM message in bytes [50-300 Bytes]
//double baseline= 2550.0;     // Baseline distance in meter (150m for urban, 320m for freeway)

int testing = 0;

int m_tdma_enable = 1;
int m_tdma_slottime_us = 1000;

// Initialize some values
// NOTE: commandline parser is currently (05.04.2019) not working for uint8_t (Bug 2916)

// Create node container to hold all UEs
//NodeContainer allNodesCon;

NodeContainer allNodesCon;
NetDeviceContainer tdmaDataDevices;
NetDeviceContainer csmaDataDevices;
Ipv4InterfaceContainer tdmaIpInterfaces;

uint16_t simTime = 50;                  // Simulation time in seconds
uint32_t numVeh = 200;                  // Number of vehicles
double txPower = 6.7;                // Transmission power in dBm
double rxSensitivity = -85.0;        // Receive sensitivity in dBm
double pdrRangeMeters = 150.0;        // Distance used by periodic/aperiodic PDR statistics
int testdistance = 150;
std::string scenarioMode = "trace";   // trace: original large mobility traces; small-static: generated small scenario; carla: CARLA-driven scenario
double smallStaticNodeSpacingMeters = 50.0;
uint32_t smallStaticLaneCount = 1;
double smallStaticLaneWidthMeters = 3.5;


int run_num = 0;
bool slotgroup_ena = 0;//slotgroup_ena = 1为启用原有时隙组，使非周期包能够进入 CSMA 发送窗口；当前关闭原有时隙组CSMA接入
bool adj_ena_sg = 0;//是否启用时隙调整for时隙组
bool variable_packet_size_ena = 1;//非周期包使用200~1200B离散随机长度；周期BSM仍固定
double adjRatio_low_sg = 0.4;
double adjRatio_high_sg = 0.8;

double frameadj_cut_ratio_ths_ = 0.4;
double frameadj_cut_ratio_ehs_ = 0.6;
double frameadj_exp_ratio_ = 0.9;
int adjEna = 1;
int adjFrameEna =1;  //动态帧长调整开关
int framelen = 64;
int framelenUp = 128;
int framelenLow = 32;



int m_wavePacketSize = 200;
double m_waveInterval = 0.1;
bool g_enableAperiodicTraffic = false; //关闭非周期性数据包生成
double g_aperiodicBaseIntervalMs = 50.0;
double g_aperiodicExponentialMeanMs = 50.0;
bool g_enablePerceptionDemand = false;
double g_perceptionIntervalMs = 100.0;
double g_perceptionFirstDelayMs = 1100.0;
// 当前所有节点固定产生5槽任务；可改为1或10后重新编译。
constexpr uint32_t g_perceptionRequiredSlots = 5;
std::string g_perceptionTypeRatios; //感知需求比例
std::vector<uint32_t> g_perceptionSlotsByNode;
constexpr bool g_enablePerceptionTwoHopReuse = false;//关闭允许两跳感知复用机制
bool g_enableCarlaPerception = false;
std::string g_carlaGrpcHost = "localhost";
uint32_t g_carlaGrpcPort = 1337;
double m_gpsAccuracyNs = 10000; ///< GPS accuracy
std::vector <double> m_txSafetyRanges; ///< list of ranges
double m_txMaxDelayMs = 10;
int64_t m_streamIndex = 0;
WaveBsmHelper m_waveBsmHelper; ///< helper

std::string tracefile;                  // Name of the tracefile
std::string tracefile_200 = PROJECT_SOURCE_PATH "/mobility/map.mobility-200n.tcl";
std::string tracefile_400 = PROJECT_SOURCE_PATH "/mobility/map.mobility-400n.tcl";
std::string tracefile_600 = PROJECT_SOURCE_PATH "/mobility/map.mobility-600n.tcl";
std::string tracefile_800 = PROJECT_SOURCE_PATH "/mobility/map.mobility-800n.tcl";
std::string tracefile_1000 = PROJECT_SOURCE_PATH "/mobility/map.mobility-1000n.tcl";
std::string tracefile_1200 = PROJECT_SOURCE_PATH "/mobility/map.mobility-1200n.tcl";
std::string tracefile_1400 = PROJECT_SOURCE_PATH "/mobility/map.mobility-1400n.tcl";
std::string tracefile_1600 = PROJECT_SOURCE_PATH "/mobility/map.mobility-1600n.tcl";
//std::string tracefile="/home/wu/workspace/ns-3_c-v2x-master/mobility/city-big/updated-350-adj-all_1.tcl";                  // Name of the tracefile

//std::string m_flowOutFile;
//std::string m_outputPrefix;
//std::string m_netFileString;
//std::string m_osmFileString;

int m_loadBuildings = 0;
std::string bldgFile;// = "src/wave/examples/9gong/buildings.xml";

// Responders users 
//NodeContainer ueVeh;

static uint32_t g_statusPeriodSeconds = 1;
static bool g_writeDelaySamples = false;

struct TrafficTotals
{
  uint64_t tx = 0;
  uint64_t rxAll = 0;
  uint64_t expectedRx = 0;
  uint64_t rxInRange = 0;
  uint64_t delaySampleCount = 0;
  uint64_t delaySumUs = 0;
};

struct TrafficWindow
{
  uint64_t tx = 0;
  uint64_t rxAll = 0;
  uint64_t expectedRx = 0;
  uint64_t rxInRange = 0;
  uint64_t delaySampleCount = 0;
  uint64_t delaySumUs = 0;
};

static TrafficTotals g_periodicTotals;
static TrafficTotals g_aperiodicTotals;
GlobalPacketDropController& dropController = GlobalPacketDropController::GetInstance();
static std::unordered_set<uint64_t> g_tdmaCollisionPackets;
static std::unordered_set<uint64_t> g_csmaCollisionPackets;
static std::map<Mac48Address, Ptr<Node>> g_collisionSenderNodes;
// Urban scenario: keep collision accounting on the same 150 m spatial scope
// used by the periodic/aperiodic PDR statistics.
static constexpr double g_collisionRangeMeters = 150.0;

struct CarlaMobilityBinding
{
  uint32_t nodeIndex = 0;
  int vehicleId = -1;
  Vector initialNs3Position = Vector (0.0, 0.0, 0.0);
  Vector initialCarlaPosition = Vector (0.0, 0.0, 0.0);
};

static std::vector<Ptr<TdmaSatmac>> g_perceptionSatmacs;
// 上一次打印时的累计值，用差值统计当前输出间隔。
static uint64_t g_previousPerceptionRequests = 0;
static uint64_t g_previousPerceptionCompleted = 0;
static std::unique_ptr<carla::CarlaAdapter::Stub> g_carlaStub;
static std::vector<int> g_nodeIndexToVehicleId;
static std::unordered_map<int, int> g_stiToVehicleId;
static std::vector<CarlaMobilityBinding> g_carlaMobilityBindings;
static uint32_t g_carlaStepOkCount = 0;
static uint32_t g_carlaStepFailCount = 0;
static uint32_t g_carlaMobilitySyncOkCount = 0;
static uint32_t g_carlaMobilitySyncFailCount = 0;
static uint32_t g_carlaPerceptionReadOkCount = 0;
static uint32_t g_carlaPerceptionReadFailCount = 0;
static uint32_t g_carlaPerceptionLastDetectionCount = 0;
static int64_t g_carlaPerceptionLastRadarTimestampMs = -1;
static Vector g_carlaLastSyncedNode0Position = Vector (0.0, 0.0, 0.0);
static bool g_carlaHasSyncedNode0Position = false;
static int64_t g_carlaLastMobilitySyncTimeMs = -1;
static double g_carlaMaxPlanarShiftMeters = 0.0;

static // 统计周期业务首个分片的首次PHY发送，重传不重复采样
void
RecordPeriodicPhyAccess (Ptr<TdmaSatmac> satmac, Ptr<const Packet> packet, double txPowerW)
{
  (void) txPowerW;
  BsmTimeTag generated;
  AperiodicTag aperiodic;
  if (!packet->PeekPacketTag (generated) || packet->PeekPacketTag (aperiodic))
    return;
  WifiMacHeader header;
  Ptr<Packet> copy = packet->Copy ();
  if (copy->RemoveHeader (header) == 0 || !header.IsData () ||
      header.IsRetry () || header.GetFragmentNumber () != 0)
    return;
  // 标签为32位微秒；无符号差值处理回绕，要求单包等待短于一个回绕周期（约71.6分钟）。
  const uint32_t nowUs = static_cast<uint32_t> (Simulator::Now ().GetMicroSeconds ());
  const uint32_t delayUs = nowUs - generated.getSendingTimeUs ();
  satmac->RecordPeriodicAccessDelay (MicroSeconds (delayUs));
}

bool
IsLahmacCollisionReason (WifiPhyRxfailureReason reason)
{
  // These reasons correspond to the receiver states for which lahmac fired
  // its custom PhyRxCollisionDrop trace.  BUSY_DECODING_PREAMBLE and
  // PREAMBLE_DETECTION_PACKET_SWITCH are the split-out equivalents used by
  // this newer ns-3 PHY during overlapping preamble reception.
  return reason == CHANNEL_SWITCHING ||
         reason == RXING ||
         reason == TXING ||
         reason == BUSY_DECODING_PREAMBLE ||
         reason == PREAMBLE_DETECTION_PACKET_SWITCH;
}

static void
PhyRxCollisionDropTrace (bool isTdma,
                         Ptr<Node> receiverNode,
                         Ptr<const Packet> packet,
                         WifiPhyRxfailureReason reason)
{
  if (!packet || !receiverNode || !IsLahmacCollisionReason (reason))
    {
      return;
    }

  BsmTimeTag applicationTag;
  if (!packet->PeekPacketTag (applicationTag))
    {
      return;
    }

  Ptr<Packet> packetCopy = packet->Copy ();
  WifiMacHeader header;
  if (packetCopy->RemoveHeader (header) == 0)
    {
      return;
    }

  auto sender = g_collisionSenderNodes.find (header.GetAddr2 ());
  if (sender == g_collisionSenderNodes.end () || !sender->second)
    {
      return;
    }

  Ptr<MobilityModel> receiverMobility = receiverNode->GetObject<MobilityModel> ();
  Ptr<MobilityModel> senderMobility = sender->second->GetObject<MobilityModel> ();
  if (!receiverMobility || !senderMobility)
    {
      return;
    }

  const double distance = receiverMobility->GetDistanceFrom (senderMobility);
  if (distance <= 0.0 || distance >= g_collisionRangeMeters)
    {
      return;
    }

  // A broadcast can fail at several receivers.  lahmac's PCR denominator is
  // a packet count, so count each transmitted packet at most once per device
  // type instead of counting receiver-side copies multiple times.
  if (isTdma)
    {
      g_tdmaCollisionPackets.insert (packet->GetUid ());
    }
  else
    {
      g_csmaCollisionPackets.insert (packet->GetUid ());
    }
}

static bool InitializeCarlaPerceptionBinding (void);
static void PrintCarlaPerceptionBinding (void);
static void ScheduleNextCarlaTimeStep (void);
static void AdvanceCarlaTimeStep (void);
static void SyncCarlaMobilityToNs3 (void);
static void PrintCarlaPerceptionSummary (void);
static void FinishCarlaPerception (void);
static bool IsCarlaScenario (void);
static void PrintMobilitySample (const std::string& label);

static double
PlanarDistance (const Vector& a, const Vector& b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt (dx * dx + dy * dy);
}

void
HandlePerceptionRead (int globalSti, Time now)
{
  if (!g_enableCarlaPerception || !g_carlaStub)
    {
      NS_LOG_DEBUG ("Perception read executed at t="
                    << now.GetMilliSeconds () << " ms by globalSti="
                    << globalSti << " without CARLA binding");
      return;
    }

  auto it = g_stiToVehicleId.find (globalSti);
  if (it == g_stiToVehicleId.end ())
    {
      ++g_carlaPerceptionReadFailCount;
      NS_LOG_WARN ("Perception read has no CARLA vehicle mapping for globalSti="
                   << globalSti);
      return;
    }

  carla::Number request;
  request.set_num (it->second);
  carla::RadarData radarData;
  grpc::ClientContext clientContext;
  clientContext.set_deadline (std::chrono::system_clock::now () +
                              std::chrono::seconds (2));
  grpc::Status status = g_carlaStub->GetRadarData (&clientContext, request, &radarData);
  if (!status.ok ())
    {
      ++g_carlaPerceptionReadFailCount;
      NS_LOG_WARN ("GetRadarData failed for globalSti=" << globalSti
                   << " vehicleId=" << it->second
                   << " error=" << status.error_message ());
      return;
    }

  ++g_carlaPerceptionReadOkCount;
  g_carlaPerceptionLastDetectionCount = radarData.detections_size ();
  g_carlaPerceptionLastRadarTimestampMs = radarData.timestamp ();
  NS_LOG_DEBUG ("Perception read executed at t="
                << now.GetMilliSeconds () << " ms by globalSti="
                << globalSti
                << " vehicleId=" << radarData.vehicleid ()
                << " radarTs=" << radarData.timestamp ()
                << " detections=" << radarData.detections_size ());
}

static bool
InitializeCarlaPerceptionBinding (void)
{
  if (!g_enableCarlaPerception)
    {
      g_carlaStub.reset ();
      g_nodeIndexToVehicleId.clear ();
      g_stiToVehicleId.clear ();
      g_carlaStepOkCount = 0;
      g_carlaStepFailCount = 0;
      g_carlaMobilitySyncOkCount = 0;
      g_carlaMobilitySyncFailCount = 0;
      g_carlaPerceptionReadOkCount = 0;
      g_carlaPerceptionReadFailCount = 0;
      g_carlaPerceptionLastDetectionCount = 0;
      g_carlaPerceptionLastRadarTimestampMs = -1;
      g_carlaHasSyncedNode0Position = false;
      g_carlaLastMobilitySyncTimeMs = -1;
      g_carlaMaxPlanarShiftMeters = 0.0;
      g_carlaMobilityBindings.clear ();
      return true;
    }

  std::ostringstream target;
  target << g_carlaGrpcHost << ":" << g_carlaGrpcPort;
  auto channel = grpc::CreateChannel (target.str (), grpc::InsecureChannelCredentials ());
  g_carlaStub = carla::CarlaAdapter::NewStub (channel);

  google::protobuf::Empty empty;
  grpc::ClientContext clientContext;
  clientContext.set_deadline (std::chrono::system_clock::now () +
                              std::chrono::seconds (2));
  carla::ActorIds actorIds;
  grpc::Status status = g_carlaStub->GetManagedActorsIds (&clientContext, empty, &actorIds);
  if (!status.ok ())
    {
      NS_FATAL_ERROR ("GetManagedActorsIds failed: " + status.error_message ());
      return false;
    }

  if (actorIds.actorid_size () != static_cast<int> (allNodesCon.GetN ()))
    {
      std::ostringstream oss;
      oss << "CARLA managed vehicle count mismatch: ns-3 nodes="
          << allNodesCon.GetN () << ", managed actors=" << actorIds.actorid_size ()
          << ". Start radar_perception.py with --num-vehicles="
          << allNodesCon.GetN ();
      NS_FATAL_ERROR (oss.str ());
      return false;
    }

  g_nodeIndexToVehicleId.assign (allNodesCon.GetN (), -1);
  g_stiToVehicleId.clear ();
  g_carlaMobilityBindings.clear ();
  g_carlaStepOkCount = 0;
  g_carlaStepFailCount = 0;
  g_carlaMobilitySyncOkCount = 0;
  g_carlaMobilitySyncFailCount = 0;
  g_carlaPerceptionReadOkCount = 0;
  g_carlaPerceptionReadFailCount = 0;
  g_carlaPerceptionLastDetectionCount = 0;
  g_carlaPerceptionLastRadarTimestampMs = -1;
  g_carlaHasSyncedNode0Position = false;
  g_carlaLastMobilitySyncTimeMs = -1;
  g_carlaMaxPlanarShiftMeters = 0.0;
  for (uint32_t i = 0; i < allNodesCon.GetN (); ++i)
    {
      int vehicleId = actorIds.actorid (i);
      g_nodeIndexToVehicleId[i] = vehicleId;

      Ptr<TdmaSatmac> satmac = g_perceptionSatmacs[i];
      if (satmac == 0)
        {
          std::ostringstream oss;
          oss << "Missing TdmaSatmac for node index " << i;
          NS_FATAL_ERROR (oss.str ());
          return false;
        }

      g_stiToVehicleId[satmac->GetGlobalSti ()] = vehicleId;

      Ptr<Node> node = allNodesCon.Get (i);
      Ptr<MobilityModel> mobility = node ? node->GetObject<MobilityModel> () : 0;
      if (mobility == 0)
        {
          std::ostringstream oss;
          oss << "Missing MobilityModel for node index " << i;
          NS_FATAL_ERROR (oss.str ());
          return false;
        }

      carla::Number vehicleRequest;
      vehicleRequest.set_num (vehicleId);
      carla::Vehicle vehicle;
      grpc::ClientContext vehicleContext;
      vehicleContext.set_deadline (std::chrono::system_clock::now () +
                                   std::chrono::seconds (2));
      grpc::Status vehicleStatus =
        g_carlaStub->GetManagedActorById (&vehicleContext, vehicleRequest, &vehicle);
      if (!vehicleStatus.ok ())
        {
          std::ostringstream oss;
          oss << "GetManagedActorById failed during CARLA binding for node index "
              << i << " vehicleId=" << vehicleId
              << " error=" << vehicleStatus.error_message ();
          NS_FATAL_ERROR (oss.str ());
          return false;
        }

      CarlaMobilityBinding binding;
      binding.nodeIndex = i;
      binding.vehicleId = vehicleId;
      binding.initialCarlaPosition = Vector (vehicle.location ().x (),
                                             vehicle.location ().y (),
                                             vehicle.location ().z ());
      if (IsCarlaScenario ())
        {
          mobility->SetPosition (binding.initialCarlaPosition);
        }
      binding.initialNs3Position = mobility->GetPosition ();
      g_carlaMobilityBindings.push_back (binding);
    }

  PrintCarlaPerceptionBinding ();
  if (IsCarlaScenario ())
    {
      PrintMobilitySample ("ScenarioNodesFromCarla(sample):");
    }
  ScheduleNextCarlaTimeStep ();
  return true;
}

static void
PrintCarlaPerceptionBinding (void)
{
  if (!g_enableCarlaPerception)
    {
      return;
    }

  std::ostringstream oss;
  oss << "Perception CARLA binding:";
  const uint32_t sampleCount =
    std::min<uint32_t> (5, static_cast<uint32_t> (g_perceptionSatmacs.size ()));
  for (uint32_t i = 0; i < sampleCount; ++i)
    {
      Ptr<TdmaSatmac> satmac = g_perceptionSatmacs[i];
      oss << " node" << i
          << "(sti=" << (satmac ? satmac->GetGlobalSti () : -1) << ")"
          << "->vehicle" << g_nodeIndexToVehicleId[i];
    }
  if (g_perceptionSatmacs.size () > sampleCount)
    {
      oss << " ... totalNodes=" << g_perceptionSatmacs.size ();
    }
  std::cout << oss.str () << std::endl;
}

static void
ScheduleNextCarlaTimeStep (void)
{
  if (!g_enableCarlaPerception || !g_carlaStub)
    {
      return;
    }

  Simulator::Schedule (MilliSeconds (50), &AdvanceCarlaTimeStep);
}

static void
AdvanceCarlaTimeStep (void)
{
  if (!g_enableCarlaPerception || !g_carlaStub)
    {
      return;
    }

  google::protobuf::Empty empty;
  grpc::ClientContext clientContext;
  carla::Boolean stepResult;
  grpc::Status status = g_carlaStub->ExecuteOneTimeStep (&clientContext, empty, &stepResult);
  if (!status.ok () || !stepResult.value ())
    {
      ++g_carlaStepFailCount;
      NS_LOG_WARN ("ExecuteOneTimeStep failed at t=" << Simulator::Now ().GetMilliSeconds ()
                   << " ms error="
                   << (status.ok () ? std::string ("server returned false")
                                    : status.error_message ()));
      return;
    }

  ++g_carlaStepOkCount;
  SyncCarlaMobilityToNs3 ();
  ScheduleNextCarlaTimeStep ();
}

static void
SyncCarlaMobilityToNs3 (void)
{
  if (!g_enableCarlaPerception || !g_carlaStub || g_carlaMobilityBindings.empty ())
    {
      return;
    }

  bool allOk = true;
  for (const CarlaMobilityBinding& binding : g_carlaMobilityBindings)
    {
      carla::Number request;
      request.set_num (binding.vehicleId);
      carla::Vehicle vehicle;
      grpc::ClientContext clientContext;
      clientContext.set_deadline (std::chrono::system_clock::now () +
                                  std::chrono::seconds (2));
      grpc::Status status = g_carlaStub->GetManagedActorById (&clientContext, request, &vehicle);
      if (!status.ok ())
        {
          allOk = false;
          NS_LOG_WARN ("GetManagedActorById failed for node" << binding.nodeIndex
                       << " vehicleId=" << binding.vehicleId
                       << " error=" << status.error_message ());
          continue;
        }

      Ptr<Node> node = allNodesCon.Get (binding.nodeIndex);
      Ptr<MobilityModel> mobility = node ? node->GetObject<MobilityModel> () : 0;
      if (mobility == 0)
        {
          allOk = false;
          NS_LOG_WARN ("Missing MobilityModel for node" << binding.nodeIndex);
          continue;
        }

      const Vector currentCarlaPosition (vehicle.location ().x (),
                                         vehicle.location ().y (),
                                         vehicle.location ().z ());
      const Vector syncedPosition = IsCarlaScenario ()
        ? currentCarlaPosition
        : Vector (
            binding.initialNs3Position.x +
              (currentCarlaPosition.x - binding.initialCarlaPosition.x),
            binding.initialNs3Position.y +
              (currentCarlaPosition.y - binding.initialCarlaPosition.y),
            binding.initialNs3Position.z);
      mobility->SetPosition (syncedPosition);
      g_carlaMaxPlanarShiftMeters =
        std::max (g_carlaMaxPlanarShiftMeters,
                  PlanarDistance (syncedPosition, binding.initialNs3Position));
      if (binding.nodeIndex == 0)
        {
          g_carlaLastSyncedNode0Position = syncedPosition;
          g_carlaHasSyncedNode0Position = true;
        }
    }

  if (allOk)
    {
      ++g_carlaMobilitySyncOkCount;
    }
  else
    {
      ++g_carlaMobilitySyncFailCount;
    }
  g_carlaLastMobilitySyncTimeMs = Simulator::Now ().GetMilliSeconds ();
}

static void
PrintCarlaPerceptionSummary (void)
{
  if (!g_enableCarlaPerception)
    {
      return;
    }

  const bool pass = g_carlaStepOkCount > 0 &&
                    g_carlaStepFailCount == 0 &&
                    g_carlaMobilitySyncOkCount > 0 &&
                    g_carlaMobilitySyncFailCount == 0 &&
                    g_carlaPerceptionReadOkCount > 0 &&
                    g_carlaPerceptionReadFailCount == 0;

  std::cout << "CarlaPerceptionSummary:"
            << " enabled=1"
            << " grpc=" << g_carlaGrpcHost << ":" << g_carlaGrpcPort
            << " vehicles=" << g_stiToVehicleId.size ()
            << " stepOk=" << g_carlaStepOkCount
            << " stepFail=" << g_carlaStepFailCount
            << " mobilitySyncOk=" << g_carlaMobilitySyncOkCount
            << " mobilitySyncFail=" << g_carlaMobilitySyncFailCount
            << " lastSyncMs=" << g_carlaLastMobilitySyncTimeMs
            << " maxPlanarShiftM=" << std::fixed << std::setprecision (2)
            << g_carlaMaxPlanarShiftMeters
            << " readOk=" << g_carlaPerceptionReadOkCount
            << " readFail=" << g_carlaPerceptionReadFailCount
            << " lastRadarTsMs=" << g_carlaPerceptionLastRadarTimestampMs
            << " lastDetections=" << g_carlaPerceptionLastDetectionCount;
  if (g_carlaHasSyncedNode0Position)
    {
      std::cout << " node0Pos=(" << g_carlaLastSyncedNode0Position.x
                << "," << g_carlaLastSyncedNode0Position.y
                << "," << g_carlaLastSyncedNode0Position.z << ")";
    }
  std::cout << " result=" << (pass ? "PASS" : "WARN")
            << std::defaultfloat
            << std::endl;
}

static void
FinishCarlaPerception (void)
{
  if (!g_enableCarlaPerception || !g_carlaStub)
    {
      return;
    }

  google::protobuf::Empty request;
  google::protobuf::Empty response;
  grpc::ClientContext clientContext;
  clientContext.set_deadline (std::chrono::system_clock::now () +
                              std::chrono::seconds (2));
  grpc::Status status = g_carlaStub->Finish (&clientContext, request, &response);
  std::cout << "CarlaFinish:"
            << " result=" << (status.ok () ? "ok" : "fail");
  if (!status.ok ())
    {
      std::cout << " error=" << status.error_message ();
    }
  std::cout << std::endl;
}

// void 
// PrintStatus (uint32_t s_period, Ptr<OutputStreamWrapper> log_simtime)
// {
// 	double pir_mean, delta_mean;
// 	int pir_max, pir_min, delta_max, delta_min;
// 	pir_mean = m_waveBsmHelper.GetWaveBsmStats ()->GetPIR(&pir_max, &pir_min);
// 	m_waveBsmHelper.GetWaveBsmStats ()->ResetRecvTimeMap();

// 	delta_mean = m_waveBsmHelper.GetWaveBsmStats ()->GetPktRecvDeltaTimeUs(&delta_max, &delta_min);

// 	std::vector<int> *tmpvec = m_waveBsmHelper.GetWaveBsmStats ()->GetPktRecvDeltaTimeUs_vec();
// 	std::vector<int>::iterator iter;
// 	// for(iter = tmpvec->begin(); iter != tmpvec->end(); iter++)
// 	// {
// 	// 	*log_deltatime->GetStream() << *iter << std::endl;
// 	// }

// 	m_waveBsmHelper.GetWaveBsmStats ()->ResetPktRecvDeltaTimeUs();

// 	//std::cout << delta_mean << " " << delta_max << " " << delta_min << std::endl;

// 	int wavePktsSent = m_waveBsmHelper.GetWaveBsmStats ()->GetTxPktCount ();
// 	//PktsSent_count += wavePktsSent;
// 	int wavePktsReceived = m_waveBsmHelper.GetWaveBsmStats ()->GetRxPktCount ();
// 	PktsRecv_count += wavePktsReceived;
// 	double bsmpdr = m_waveBsmHelper.GetWaveBsmStats ()->GetBsmPdr(1);
// 	double culbsmpdr = m_waveBsmHelper.GetWaveBsmStats ()->GetCumulativeBsmPdr(1);
// 	//  NS_LOG_UNCOND ("At t=" << (Simulator::Now ()).GetSeconds () << "s BSM_PDR1=" << wavePDR1_2 );

// 	//LPF output format
// 	// *log_simtime->GetStream() << Simulator::Now ().GetSeconds () << " "<<collision_count << " "
// 	// 		<<wavePktsSent<<" "<<wavePktsReceived<< " " << bsmpdr << " " << culbsmpdr << " "
// 	// 		<< pir_mean << " " << pir_max << " " << pir_min << " "
// 	// 		<< (int)delta_mean << " " << delta_max << " " << delta_min << std::endl;

// 	uint32_t txCount = TxCounter::GetInstance().GetCount();

// 	double pcr = (double)(collision_count + dropController.GetDropCount()) / (double)txCount;
// 	std::cout << "t=" <<  Simulator::Now().GetSeconds() <<  " Collision "<<collision_count
// 			<<" tdma/csma Collision "<<dropController.GetDropCount()
// 			<<" PCR "<< std::setprecision(3) <<pcr
// 			<<" Rx_count "<< PktsRecv_count
// 			<<" Tx_count "<< txCount
// 			<<" Rx/PDR/CPDR " << std::setprecision(3) << wavePktsReceived << " " << bsmpdr << " " << culbsmpdr
// 			<< " PIR Mean/Max/Min "<< std::setprecision(20) << pir_mean << " " << pir_max << " " << pir_min
// 			<<" Delta Mean/Max/Min " << std::setprecision(20) << (int)delta_mean << " " << delta_max << " " << delta_min << std::endl;

// 	m_waveBsmHelper.GetWaveBsmStats ()->SetRxPktCount (0);
// 	m_waveBsmHelper.GetWaveBsmStats ()->SetTxPktCount (0);
// 	for (int index = 1; index <= 1; index++)
// 	{
// 	  m_waveBsmHelper.GetWaveBsmStats ()->SetExpectedRxPktCount (index, 0);
// 	  m_waveBsmHelper.GetWaveBsmStats ()->SetRxPktInRangeCount (index, 0);
// 	}

//     Simulator::Schedule(Seconds(s_period), &PrintStatus, s_period,log_simtime);
// }

TrafficWindow
CollectTrafficWindow (Ptr<WaveBsmStats> stats,
                      TrafficTotals& totals,
                      Ptr<OutputStreamWrapper> delayLog)
{
  TrafficWindow window;
  window.tx = stats->GetTxPktCount ();
  window.rxAll = stats->GetRxPktCount ();
  window.expectedRx = stats->GetExpectedRxPktCount (1);
  window.rxInRange = stats->GetRxPktInRangeCount (1);
  std::vector<int>* delaySamples = stats->GetPktRecvDeltaTimeUs_vec ();

  for (int delayUs : *delaySamples)
    {
      window.delaySumUs += static_cast<uint64_t> (delayUs);
      if (g_writeDelaySamples && delayLog)
        {
          *delayLog->GetStream () << delayUs << std::endl;
        }
    }
  window.delaySampleCount = delaySamples->size ();

  totals.tx += window.tx;
  totals.rxAll += window.rxAll;
  totals.expectedRx += window.expectedRx;
  totals.rxInRange += window.rxInRange;
  totals.delaySampleCount += window.delaySampleCount;
  totals.delaySumUs += window.delaySumUs;

  stats->SetTxPktCount (0);
  stats->SetRxPktCount (0);
  stats->SetExpectedRxPktCount (1, 0);
  stats->SetRxPktInRangeCount (1, 0);
  stats->SetLateDropCount (0);
  stats->ResetPktRecvDeltaTimeUs ();
  return window;
}

void
CollectTrafficWindows (bool printProgress)
{
  TrafficWindow periodic = CollectTrafficWindow (
    m_waveBsmHelper.GetWaveBsmStats (), g_periodicTotals, log_deltatime_bsm);
  TrafficWindow aperiodic = CollectTrafficWindow (
    m_waveBsmHelper.GetAperiodicStats (), g_aperiodicTotals, log_deltatime_aper);

  if (printProgress)
    {
      const auto pdr = [] (uint64_t received, uint64_t expected) {
        if (expected == 0)
          {
            return 0.0;
          }

        // Expected receivers are sampled when the application creates the
        // packet, whereas in-range receptions are sampled when the packet is
        // delivered.  A moving receiver can cross the range boundary during
        // the TDMA queueing/air delay.  Preserve the original WaveBsmStats
        // semantics and do not report that boundary effect as PDR > 100%.
        return std::min (1.0,
                         static_cast<double> (received) /
                           static_cast<double> (expected));
      };
      const auto meanDelay = [] (uint64_t sum, uint64_t count) {
        return count > 0 ? static_cast<int64_t> (sum / count) : int64_t {-1};
      };
      const uint64_t tdmaCollisionCount = g_tdmaCollisionPackets.size ();
      // 保留原碰撞统计输出所需的计算；恢复输出时一并取消注释。
      // const uint64_t csmaCollisionCount = g_csmaCollisionPackets.size ();
      // const uint64_t sameDeviceCollisionCount = tdmaCollisionCount + csmaCollisionCount;
      // const uint64_t crossDeviceCollisionCount = dropController.GetDropCount ();
      // const uint64_t applicationTxCount = g_periodicTotals.tx + g_aperiodicTotals.tx;
      // const double packetCollisionRate = applicationTxCount > 0
      //   ? static_cast<double> (sameDeviceCollisionCount + crossDeviceCollisionCount) /
      //       applicationTxCount
      //   : 0.0;
      std::cout << std::defaultfloat << std::setprecision (6)
                << "t=" << Simulator::Now ().GetSeconds ()
                << " TDMA_Collision=" << tdmaCollisionCount
                //<< " CSMA_Collision=" << csmaCollisionCount
                //<< " Total_Collision=" << sameDeviceCollisionCount
                //<< " tdma/csma Collision=" << crossDeviceCollisionCount
                //<< " PCR=" << std::fixed << std::setprecision (3)
                //<< packetCollisionRate
                << " Periodic: Tx=" << g_periodicTotals.tx
                << " Rx=" << g_periodicTotals.rxAll
                << " PDR/CPDR "
                << std::fixed << std::setprecision (3)
                << pdr (periodic.rxInRange, periodic.expectedRx)
                << " " << pdr (g_periodicTotals.rxInRange,
                                g_periodicTotals.expectedRx)
                << " DelayMean/DelayMeanCount="
                << meanDelay (periodic.delaySumUs, periodic.delaySampleCount)
                << "/" << meanDelay (g_periodicTotals.delaySumUs,
                                      g_periodicTotals.delaySampleCount);
      // 非周期业务关闭时，不输出这一段。
      if (g_enableAperiodicTraffic)
        {
          std::cout << " Aperiodic: Tx=" << g_aperiodicTotals.tx
                    << " Rx=" << g_aperiodicTotals.rxAll
                    << " PDR/CPDR "
                    << pdr (aperiodic.rxInRange, aperiodic.expectedRx)
                    << " " << pdr (g_aperiodicTotals.rxInRange,
                                    g_aperiodicTotals.expectedRx)
                    << " DelayMean/DelayMeanCount="
                    << meanDelay (aperiodic.delaySumUs,
                                  aperiodic.delaySampleCount)
                    << "/" << meanDelay (g_aperiodicTotals.delaySumUs,
                                          g_aperiodicTotals.delaySampleCount);
        }

      std::cout << std::endl;
    }
}

void PrintPerceptionSummary ();

void
PrintStatus (uint32_t periodSeconds)
{
  CollectTrafficWindows (true);
  PrintPerceptionSummary ();
  Simulator::Schedule (Seconds (periodSeconds), &PrintStatus, periodSeconds);
}

void
CollectFinalTrafficWindow ()
{
  CollectTrafficWindows (false);
}

// 每秒输出累计感知统计；平均等待不包含任务执行时间。
void
PrintPerceptionSummary ()
{
  if (!g_enablePerceptionDemand)
    {
      return;
    }
  uint64_t requests = 0;
  uint64_t completed = 0;
  uint64_t dropTimeout = 0;
  Time totalWait = Seconds (0);
  for (Ptr<TdmaSatmac> satmac : g_perceptionSatmacs)
    {
      if (satmac == nullptr)
        {
          continue;
        }
      requests += satmac->GetPerceptionRequestCount ();
      completed += satmac->GetPerceptionExecuteCount ();
      dropTimeout += satmac->GetPerceptionDropTimeoutCount ();
      totalWait += satmac->GetPerceptionTotalWaitTime ();
    }
  const uint64_t windowRequests = requests - g_previousPerceptionRequests;
  const uint64_t windowCompleted = completed - g_previousPerceptionCompleted;
  // 与通信PDR一样采用本统计间隔的计数；跨边界完成的任务可能影响单窗口比值。
  const double successRate = windowRequests > 0
    ? static_cast<double> (windowCompleted) / windowRequests : 0.0;
  const double cumulativeSuccessRate = requests > 0
    ? static_cast<double> (completed) / requests : 0.0;
  g_previousPerceptionRequests = requests;
  g_previousPerceptionCompleted = completed;
  const double avgWaitMs = completed > 0
    ? totalWait.GetSeconds () * 1000.0 / static_cast<double> (completed)
    : -1.0;
  const auto oldFlags = std::cout.flags ();
  const auto oldPrecision = std::cout.precision ();
  std::cout << "Perception: requests=" << requests
            << " completed=" << completed
            << " SuccessRate/CSuccessRate " << std::fixed << std::setprecision (3)
            << successRate << " " << cumulativeSuccessRate
            << " dropTimeout=" << dropTimeout
            << " avgWaitMs=" << std::fixed << std::setprecision (3) << avgWaitMs
            << std::endl;
  std::cout.flags (oldFlags);
  std::cout.precision (oldPrecision);
}

// 仿真结束后的完整累计统计，不输出validSlots和accepted。
void
PrintFinalPerceptionSummary ()
{
  if (!g_enablePerceptionDemand)
    {
      return;
    }
  uint32_t nodes = 0;
  uint64_t requests = 0, executed = 0, interrupted = 0;
  uint64_t inProgress = 0, pending = 0, dropFull = 0, dropTimeout = 0;
  Time totalWait = Seconds (0);
  for (Ptr<TdmaSatmac> satmac : g_perceptionSatmacs)
    {
      if (satmac == nullptr)
        {
          continue;
        }
      ++nodes;
      requests += satmac->GetPerceptionRequestCount ();
      executed += satmac->GetPerceptionExecuteCount ();
      interrupted += satmac->GetPerceptionInterruptedCount ();
      inProgress += satmac->IsPerceptionExecuting () ? 1 : 0;
      pending += satmac->GetPerceptionQueueDepth ();
      dropFull += satmac->GetPerceptionDropQueueFullCount ();
      dropTimeout += satmac->GetPerceptionDropTimeoutCount ();
      totalWait += satmac->GetPerceptionTotalWaitTime ();
    }
  const int64_t avgWaitUs = executed > 0
    ? totalWait.GetMicroSeconds () / static_cast<int64_t> (executed)
    : -1;
  std::cout << "PerceptionSummary: satmacNodes=" << nodes
            << " requests=" << requests
            << " executed=" << executed
            << " interrupted=" << interrupted
            << " inProgress=" << inProgress
            << " pending=" << pending
            << " dropFull=" << dropFull
            << " dropTimeout=" << dropTimeout
            << " avgWaitUs=" << avgWaitUs
            << std::endl;
}

// 结束时输出所有节点的最终资源范围，不在每秒输出中重复打印。
void
PrintPerceptionResources ()
{
  if (!g_enablePerceptionDemand)
    {
      return;
    }
  for (uint32_t i = 0; i < g_perceptionSatmacs.size (); ++i)
    {
      Ptr<TdmaSatmac> satmac = g_perceptionSatmacs[i];
      if (satmac == nullptr)
        {
          continue;
        }
      const int start = satmac->GetPerceptionSlotNum ();
      const uint32_t length = satmac->GetPerceptionResourceLength ();
      std::cout << "Resource: node=" << i
                << " comm=" << satmac->GetCommunicationSlotNum ();
      if (satmac->IsPerceptionSlotValid () && start >= 0 && length > 0)
        {
          const bool candidate = std::string (satmac->GetPerceptionResourceStateName ()) == "requesting";
          std::cout << (candidate ? " candidate=" : " perception=") << start << "-"
                    << start + static_cast<int> (length) - 1
                    << " length=" << length;
        }
      else
        {
          std::cout << " perception=none length=0";
        }
      std::cout << " state=" << satmac->GetPerceptionResourceStateName () << std::endl;
    }
}

void config();
void CheckThroughput ();

static bool
IsTraceScenario ()
{
  return scenarioMode == "trace";
}

static bool
IsSmallStaticScenario ()
{
  return scenarioMode == "small-static";
}

static bool
IsCarlaScenario ()
{
  return scenarioMode == "carla";
}

static void
PrintMobilitySample (const std::string& label)
{
  const uint32_t sampleCount = std::min<uint32_t> (numVeh, 5);
  std::cout << label;
  for (uint32_t i = 0; i < sampleCount; ++i)
    {
      Ptr<MobilityModel> mobilityModel = allNodesCon.Get (i)->GetObject<MobilityModel> ();
      Vector position = mobilityModel ? mobilityModel->GetPosition () : Vector ();
      std::cout << " node=" << i
                << "(" << position.x
                << "," << position.y
                << "," << position.z << ")";
    }
  std::cout << std::endl;
}

static void
InstallSmallStaticMobility ()
{
  NS_ABORT_MSG_IF (smallStaticLaneCount == 0,
                   "smallStaticLaneCount must be greater than zero");

  MobilityHelper mobility;
  Ptr<ListPositionAllocator> positionAlloc = CreateObject<ListPositionAllocator> ();
  for (uint32_t i = 0; i < numVeh; ++i)
    {
      const uint32_t lane = i % smallStaticLaneCount;
      const uint32_t indexInLane = i / smallStaticLaneCount;
      positionAlloc->Add (Vector (indexInLane * smallStaticNodeSpacingMeters,
                                  lane * smallStaticLaneWidthMeters,
                                  100.0));
    }

  mobility.SetPositionAllocator (positionAlloc);
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (allNodesCon);

  std::cout << "Scenario: mode=small-static"
            << " numVeh=" << numVeh
            << " spacingM=" << smallStaticNodeSpacingMeters
            << " lanes=" << smallStaticLaneCount
            << " laneWidthM=" << smallStaticLaneWidthMeters
            << std::endl;

  PrintMobilitySample ("ScenarioNodes(sample):");
}

static void
InstallCarlaPlaceholderMobility ()
{
  MobilityHelper mobility;
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (allNodesCon);

  std::cout << "Scenario: mode=carla"
            << " numVeh=" << numVeh
            << " source=CARLA"
            << " grpc=" << g_carlaGrpcHost << ":" << g_carlaGrpcPort
            << std::endl;
  std::cout << "ScenarioNodes(sample): pending-CARLA-binding" << std::endl;
}

static void
InstallTraceMobility ()
{
  if (numVeh == 200)
    {
      tracefile = tracefile_200;
    }
  else if (numVeh == 400)
    {
      tracefile = tracefile_400;
    }
  else if (numVeh == 600)
    {
      tracefile = tracefile_600;
    }
  else
    {
      NS_FATAL_ERROR ("trace scenario supports exactly 200, 400, or 600 vehicles");
    }

  std::cout << "Scenario: mode=trace"
            << " numVeh=" << numVeh
            << " tracefile=" << tracefile
            << std::endl;

  Ns2MobilityHelper ns2 = Ns2MobilityHelper (tracefile);
  ns2.Install ();
}

// 权重对应1/5/10槽节点，自动归一化；整数附近校正后取整，余数统一归1槽。
static void ConfigurePerceptionTypes ()
{
  g_perceptionSlotsByNode.assign (numVeh, g_perceptionRequiredSlots);
  if (g_perceptionTypeRatios.empty ()) return;
  std::istringstream input (g_perceptionTypeRatios);
  double ratios[3];
  for (unsigned i = 0; i < 3; ++i)
    {
      std::string token;
      NS_ABORT_MSG_IF (!std::getline (input, token, ','), "perceptionTypeRatios needs three values");
      std::istringstream number (token);
      NS_ABORT_MSG_IF (!(number >> ratios[i]) || !std::isfinite (ratios[i]) || ratios[i] < 0,
                       "perceptionTypeRatios values must be finite and non-negative");
      number >> std::ws;
      NS_ABORT_MSG_IF (!number.eof (), "Invalid perceptionTypeRatios value");
    }
  NS_ABORT_MSG_IF (!input.eof (), "perceptionTypeRatios needs exactly three values");
  // 先按最大权重缩放，避免有限但很大的输入在求和时溢出。
  const double maxWeight = std::max (ratios[0], std::max (ratios[1], ratios[2]));
  NS_ABORT_MSG_IF (maxWeight <= 0.0, "perceptionTypeRatios needs at least one positive weight");
  for (double& ratio : ratios) ratio /= maxWeight;
  const double sum = ratios[0] + ratios[1] + ratios[2];
  uint32_t counts[3];
  constexpr double integerTolerance = 1e-9; // 单位为节点数，不是比例。
  for (unsigned i = 0; i < 3; ++i)
    {
      ratios[i] /= sum;
      double expected = numVeh * ratios[i];
      const double nearest = std::round (expected);
      if (std::abs (expected - nearest) <= integerTolerance)
        expected = nearest;
      counts[i] = static_cast<uint32_t> (std::floor (expected));
    }
  NS_ABORT_MSG_IF (counts[0]+counts[1]+counts[2] > numVeh, "Invalid type counts");
  counts[0] += numVeh - counts[0] - counts[1] - counts[2];
  g_perceptionSlotsByNode.clear ();
  const uint32_t lengths[] = {1, 5, 10};
  for (unsigned i = 0; i < 3; ++i)
    g_perceptionSlotsByNode.insert (g_perceptionSlotsByNode.end (), counts[i], lengths[i]);
  // 固定独立流，不占用通信及应用已有的随机流编号；只在启动时打乱一次。
  auto random = CreateObjectWithAttributes<UniformRandomVariable> ("Stream", IntegerValue (900000));
  for (uint32_t i = numVeh; i > 1; --i)
    std::swap (g_perceptionSlotsByNode[i-1], g_perceptionSlotsByNode[random->GetInteger (0, i-1)]);
  std::cout << "PerceptionTypes: weights=" << g_perceptionTypeRatios
            << " ratios=" << ratios[0] << "," << ratios[1] << "," << ratios[2]
            << " counts=" << counts[0] << "," << counts[1] << "," << counts[2]
            << " remainderTo=1" << std::endl;
  for (uint32_t i = 0; i < numVeh; ++i)
    std::cout << "PerceptionType: node=" << i << " requiredSlots=" << g_perceptionSlotsByNode[i] << std::endl;
}

static void PrintPerceptionTypeSummary ()
{
  if (g_perceptionTypeRatios.empty ()) return;
  for (uint32_t length : {1u, 5u, 10u})
    {
      uint64_t requests=0, completed=0, timeout=0; uint32_t nodes=0;
      for (uint32_t i=0; i<g_perceptionSatmacs.size (); ++i)
        if (g_perceptionSlotsByNode[i]==length && g_perceptionSatmacs[i])
          {
            ++nodes;
            requests+=g_perceptionSatmacs[i]->GetPerceptionRequestCount ();
            completed+=g_perceptionSatmacs[i]->GetPerceptionExecuteCount ();
            timeout+=g_perceptionSatmacs[i]->GetPerceptionDropTimeoutCount ();
          }
      std::cout << "PerceptionTypeSummary: requiredSlots=" << length << " nodes=" << nodes
                << " requests=" << requests << " completed=" << completed << " dropTimeout=" << timeout << std::endl;
    }
}

int
main (int argc, char *argv[])
  {

    CommandLine cmd;
    cmd.AddValue ("perceptionTypeRatios", "Non-negative weights for 1,5,10 slots (e.g. 1,1,1); normalized automatically; remainder goes to 1-slot nodes", g_perceptionTypeRatios);
    cmd.AddValue ("scenarioMode",
                  "Scenario mode: trace, small-static, or carla",
                  scenarioMode);
    cmd.AddValue ("numVeh",
                  "Number of vehicles. trace mode supports 200/400/600; small-static/carla support small generated scenarios",
                  numVeh);
    cmd.AddValue ("simTime",
                  "Simulation time in seconds",
                  simTime);
    cmd.AddValue ("smallStaticNodeSpacingMeters",
                  "Distance between adjacent generated vehicles in small-static mode",
                  smallStaticNodeSpacingMeters);
    cmd.AddValue ("smallStaticLaneCount",
                  "Number of generated lanes in small-static mode",
                  smallStaticLaneCount);
    cmd.AddValue ("smallStaticLaneWidthMeters",
                  "Distance between generated lanes in small-static mode",
                  smallStaticLaneWidthMeters);
    cmd.AddValue ("enablePerceptionDemand",
                  "Generate periodic perception demands through BsmApplication",
                  g_enablePerceptionDemand);
    cmd.AddValue ("perceptionIntervalMs",
                  "Interval between generated perception demands in milliseconds",
                  g_perceptionIntervalMs);
    cmd.AddValue ("perceptionFirstDelayMs",
                  "Delay before the first generated perception demand in milliseconds",
                  g_perceptionFirstDelayMs);
    cmd.AddValue ("enableCarlaPerception",
                  "Read CARLA radar data when a SATMAC perception slot is executed. Supported with scenarioMode=small-static or scenarioMode=carla",
                  g_enableCarlaPerception);
    cmd.AddValue ("carlaGrpcHost",
                  "CARLA perception gRPC server host",
                  g_carlaGrpcHost);
    cmd.AddValue ("carlaGrpcPort",
                  "CARLA perception gRPC server port",
                  g_carlaGrpcPort);
    cmd.Parse (argc, argv);

    if (IsCarlaScenario ())
      {
        g_enableCarlaPerception = true;
        g_enablePerceptionDemand = true;
      }

    NS_ABORT_MSG_IF (testing != 0,
                     "The formal run expects testing=0; use --scenarioMode=small-static or --scenarioMode=carla for small scenarios");
    NS_ABORT_MSG_IF (!IsTraceScenario () && !IsSmallStaticScenario () && !IsCarlaScenario (),
                     "scenarioMode must be trace, small-static, or carla");
    if (IsTraceScenario ())
      {
        NS_ABORT_MSG_IF (numVeh != 200 && numVeh != 400 && numVeh != 600,
                         "trace scenario supports exactly 200, 400, or 600 vehicles");
      }
    else
      {
        NS_ABORT_MSG_IF (numVeh < 2,
                         "small-static/carla scenario needs at least two vehicles");
      }
    NS_ABORT_MSG_IF (simTime <= 1, "Simulation time must be greater than one second");
    NS_ABORT_MSG_IF (g_statusPeriodSeconds == 0,
                     "statusPeriod must be greater than zero");
    NS_ABORT_MSG_IF (g_enableAperiodicTraffic &&
                       (g_aperiodicBaseIntervalMs < 0.0 ||
                        g_aperiodicExponentialMeanMs < 0.0 ||
                        (g_aperiodicBaseIntervalMs == 0.0 &&
                         g_aperiodicExponentialMeanMs == 0.0)),
                     "Aperiodic intervals must be non-negative and not both zero");
    NS_ABORT_MSG_IF (g_enablePerceptionDemand && g_perceptionIntervalMs <= 0.0,
                     "perceptionIntervalMs must be positive when perception demand is enabled");
    NS_ABORT_MSG_IF (g_enablePerceptionDemand &&
                       (g_perceptionFirstDelayMs < 0.0 ||
                        g_perceptionFirstDelayMs >= simTime * 1000.0),
                     "perceptionFirstDelayMs must be non-negative and smaller than simTime");
    NS_ABORT_MSG_IF (g_enableCarlaPerception &&
                       !IsSmallStaticScenario () &&
                       !IsCarlaScenario (),
                     "CARLA perception is currently enabled only for scenarioMode=small-static or scenarioMode=carla");
    NS_ABORT_MSG_IF (g_enableCarlaPerception && !g_enablePerceptionDemand,
                     "CARLA perception reads are triggered by perception demands; enable --enablePerceptionDemand=1 together with --enableCarlaPerception=1");

    ConfigurePerceptionTypes ();
    if (g_enablePerceptionDemand)
      {
        NS_ABORT_MSG_IF (g_perceptionRequiredSlots != 1 &&
                         g_perceptionRequiredSlots != 5 && g_perceptionRequiredSlots != 10,
                         "Perception requires 1, 5 or 10 contiguous slots");
        std::cout << "PerceptionConfig:"
                  << " enabled=1"
                  << " intervalMs=" << g_perceptionIntervalMs
                  << " firstDelayMs=" << g_perceptionFirstDelayMs
                  << " requiredSlots=" << (g_perceptionTypeRatios.empty () ? std::to_string (g_perceptionRequiredSlots) : "mixed")
                  << " deadlineMs=100"
                  << " twoHopReuse="
                  << (g_enablePerceptionTwoHopReuse ? 1 : 0)
                  << " carla=" << (g_enableCarlaPerception ? 1 : 0);
        if (g_enableCarlaPerception)
          {
            std::cout << " grpc=" << g_carlaGrpcHost << ":" << g_carlaGrpcPort;
          }
        std::cout
                  << std::endl;
      }

    RunNumber::GetInstance().SetRunNum(run_num);  // 将 run_num 设置到 RunNumber 实例中
	RunNumber::GetInstance().SetAdjEnaSg(adj_ena_sg);
	RunNumber::GetInstance().SetAdjRatioLowSg(adjRatio_low_sg);
	RunNumber::GetInstance().SetAdjRatioHighSg(adjRatio_high_sg);
	RunNumber::GetInstance().SetEnaSg(slotgroup_ena);
	RunNumber::GetInstance().SetVariablePacketSizeEna(variable_packet_size_ena);

    ns3::RngSeedManager::SetSeed(13);

    AsciiTraceHelper ascii;
 //   log_simtime = ascii.CreateFileStream(simtime);
	if (g_writeDelaySamples)
	  {
	    log_deltatime_bsm = ascii.CreateFileStream(deltatime_file_bsm);
	    log_deltatime_aper = ascii.CreateFileStream(deltatime_file_aper);
	  }
//    log_rx_data = ascii.CreateFileStream(rx_data);
//    log_tx_data = ascii.CreateFileStream(tx_data);
//    log_connections = ascii.CreateFileStream(connections);
//    log_positions = ascii.CreateFileStream(positions);

    NS_LOG_INFO ("Starting network configuration...");

	    config();
	    BsmApplication::ResetPeriodicNodeCounters ();
	    TdmaSatmac::ResetDebugCounters ();
	    MacLayerController::ResetDebugCounters ();

	//*log_simtime->GetStream() << "Simtime;TotalRx;TotalTx;PRR" << std::endl;
	//Simulator::Schedule(Seconds(1), &PrintStatus, 1, log_simtime);
	Simulator::Schedule(Seconds(g_statusPeriodSeconds),
	                    &PrintStatus,
	                    g_statusPeriodSeconds);
	CheckThroughput ();

	NS_LOG_INFO ("Starting Simulation...");
		Simulator::Stop(MilliSeconds(simTime*1000+40));
			Simulator::Run();
				CollectFinalTrafficWindow ();
                    if (g_enablePerceptionDemand)
                      {
                        PrintFinalPerceptionSummary ();
                        PrintPerceptionTypeSummary ();
                        PrintPerceptionResources ();
                      }
					PrintCarlaPerceptionSummary ();
					FinishCarlaPerception ();
				Simulator::Destroy();

	NS_LOG_INFO("Simulation done.");
	return 0;
}
/* ********************************************************
 * 			TDMA  Configuration
 *********************************************************/
void satmac_par_config(){

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/SlotTime", TimeValue(MicroSeconds(m_tdma_slottime_us)));

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/AdjEnable", IntegerValue(adjEna));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/AdjFrameEnable", IntegerValue(adjFrameEna));

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/FrameLen", IntegerValue(framelen));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/AdjFrameLowerBound", IntegerValue(framelenLow));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/AdjFrameUpperBound", IntegerValue(framelenUp));

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/SlotMemory", IntegerValue(1));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/SlotLife", IntegerValue(3));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/C3HThreshold", IntegerValue(3));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/AdjThreshold", IntegerValue(3));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/RandomBchIfSingle", IntegerValue(0));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/ChooseBchRandomSwitch", IntegerValue(1));

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/FrameadjExpRatio", DoubleValue(frameadj_exp_ratio_));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/FrameadjCutRatioThs", DoubleValue(frameadj_cut_ratio_ths_));
	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/FrameadjCutRatioEhs", DoubleValue(frameadj_cut_ratio_ehs_));

	Config::Set ("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/Tdma/LPFTraceFile", StringValue(lpfoutfile));
}

void config()
{
	//double freq = 5.9e9;
//	if (m_lossModel == 1)
//	{
//	  m_lossModelName = "ns3::FriisPropagationLossModel";
//	}
//	else if (m_lossModel == 2)
//	{
//	  m_lossModelName = "ns3::ItuR1411LosPropagationLossModel";
//	}
//	else if (m_lossModel == 3)
//	{
//	  m_lossModelName = "ns3::TwoRayGroundPropagationLossModel";
//	}
//	else if (m_lossModel == 4)
//	{
//	  m_lossModelName = "ns3::LogDistancePropagationLossModel";
//	}
//	else
//	{
//	  // Unsupported propagation loss model.
//	  // Treating as ERROR
//	}

	allNodesCon.Create (numVeh);
	// Name nodes
	for (uint32_t i = 0; i < numVeh; ++i)
	 {
	   std::ostringstream os;
	   // Set the Node name to the corresponding IP host address
	   os << "node-" << i+1;
	   Names::Add (os.str (), allNodesCon.Get (i));
	 }

	YansWifiChannelHelper wifiChannel2;
	wifiChannel2.SetPropagationDelay ("ns3::ConstantSpeedPropagationDelayModel");
	Config::SetDefault ("ns3::CniUrbanmicrocellPropagationLossModel::Frequency", DoubleValue(5900e6));
	Config::SetDefault ("ns3::CniUrbanmicrocellPropagationLossModel::LosEnabled", BooleanValue(true));
	wifiChannel2.AddPropagationLoss ("ns3::CniUrbanmicrocellPropagationLossModel");

	Ptr<YansWifiChannel> channel = wifiChannel2.Create ();
	YansWifiPhyHelper wifiPhy2;
	wifiPhy2.SetChannel (channel);
	wifiPhy2.Set ("ChannelSettings", StringValue ("{180, 10, BAND_5GHZ, 0}"));
	wifiPhy2.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11);
	wifiPhy2.SetErrorRateModel ("ns3::NistErrorRateModel");
	wifiPhy2.DisablePreambleDetectionModel ();
	NqosWaveMacHelper wifi80211pMac = NqosWaveMacHelper::Default ();
	Wifi80211pHelper wifi80211p = Wifi80211pHelper::Default ();

	// Setup 802.11p stuff
	wifi80211p.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
								   "DataMode",StringValue ("OfdmRate12MbpsBW10MHz"),
								   "ControlMode",StringValue ("OfdmRate12MbpsBW10MHz"),
				   "NonUnicastMode", StringValue ("OfdmRate12MbpsBW10MHz"));

	// Set Tx Power
	wifiPhy2.Set ("TxPowerStart",DoubleValue (txPower));
	wifiPhy2.Set ("TxPowerEnd", DoubleValue (txPower));
	wifiPhy2.Set ("RxSensitivity", DoubleValue (rxSensitivity));//about 200m

	tdmaDataDevices = wifi80211p.Install (wifiPhy2, wifi80211pMac, allNodesCon, 1);

	// CSMA设备的物理层配置
	YansWifiChannelHelper csmaWifiChannel;
	csmaWifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
	csmaWifiChannel.AddPropagationLoss("ns3::CniUrbanmicrocellPropagationLossModel", "Frequency", DoubleValue(5900e6), "LosEnabled", BooleanValue(true));

	Ptr<YansWifiChannel> csmaChannel = csmaWifiChannel.Create();
	YansWifiPhyHelper csmaWifiPhy;
	csmaWifiPhy.SetChannel(csmaChannel);
	csmaWifiPhy.Set("ChannelSettings", StringValue("{180, 10, BAND_5GHZ, 0}"));
	csmaWifiPhy.SetPcapDataLinkType(YansWifiPhyHelper::DLT_IEEE802_11);
	csmaWifiPhy.SetErrorRateModel ("ns3::NistErrorRateModel");
	csmaWifiPhy.DisablePreambleDetectionModel ();
	csmaWifiPhy.Set("TxPowerStart", DoubleValue(txPower));
	csmaWifiPhy.Set("TxPowerEnd", DoubleValue(txPower));
	// Keep TDMA close to the already-good baseline, but relax CSMA a little to
	// better approximate the old SATMAC project's looser receive admission.
	// -88 dBm pushes aperiodic delivery slightly above the old reference, so
	// split the difference to fine-tune toward the original result envelope.
	csmaWifiPhy.Set("RxSensitivity", DoubleValue(rxSensitivity));

	// 设置CSMA的802.11p MAC和PHY
	NqosWaveMacHelper csmaWaveMac = NqosWaveMacHelper::Default();
	Wifi80211pHelper csmaWifi = Wifi80211pHelper::Default();
	csmaWifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
	                                 "DataMode", StringValue("OfdmRate12MbpsBW10MHz"),
	                                 "ControlMode", StringValue("OfdmRate12MbpsBW10MHz"),
	                                 "NonUnicastMode", StringValue("OfdmRate12MbpsBW10MHz"));

	// 为CSMA设备安装物理层和MAC层
	csmaDataDevices = csmaWifi.Install(csmaWifiPhy, csmaWaveMac, allNodesCon);
	for (uint32_t i = 0; i < numVeh; ++i)
	{
		Ptr<WifiNetDevice> tdmaWifi = DynamicCast<WifiNetDevice>(tdmaDataDevices.Get(i));
		Ptr<WifiNetDevice> csmaWifiDevice = DynamicCast<WifiNetDevice>(csmaDataDevices.Get(i));
		NS_ABORT_MSG_IF(!tdmaWifi || !csmaWifiDevice,
		                "TDMA/CSMA device installation did not create WifiNetDevice objects");
		NS_ABORT_MSG_IF(tdmaWifi->GetPhy()->GetFrequency() != 5900 ||
		                  csmaWifiDevice->GetPhy()->GetFrequency() != 5900,
		                "TDMA and CSMA PHYs must both use 5.9 GHz");

        Ptr<OcbWifiMac> feedbackMac = DynamicCast<OcbWifiMac> (tdmaWifi->GetMac ());
        Ptr<TdmaSatmac> feedbackSatmac = feedbackMac
          ? DynamicCast<TdmaSatmac> (feedbackMac->GetTdmaObject ()) : nullptr;
        NS_ABORT_MSG_IF (!feedbackSatmac, "Missing SATMAC for local feedback");
        const bool feedbackConnected = tdmaWifi->GetPhy ()->TraceConnectWithoutContext (
          "PhyTxBegin", MakeBoundCallback (&RecordPeriodicPhyAccess, feedbackSatmac));
        NS_ABORT_MSG_IF (!feedbackConnected, "Unable to connect periodic access feedback");

		Ptr<Node> receiverNode = allNodesCon.Get(i);
		g_collisionSenderNodes[tdmaWifi->GetMac()->GetAddress()] = receiverNode;
		g_collisionSenderNodes[csmaWifiDevice->GetMac()->GetAddress()] = receiverNode;

		const bool tdmaTraceConnected = tdmaWifi->GetPhy()->TraceConnectWithoutContext(
		  "PhyRxDrop",
		  MakeBoundCallback(&PhyRxCollisionDropTrace, true, receiverNode));
		const bool csmaTraceConnected = csmaWifiDevice->GetPhy()->TraceConnectWithoutContext(
		  "PhyRxDrop",
		  MakeBoundCallback(&PhyRxCollisionDropTrace, false, receiverNode));
		NS_ABORT_MSG_IF(!tdmaTraceConnected || !csmaTraceConnected,
		                "Unable to connect PHY collision statistics traces");
	}



	if (m_tdma_enable) {
		//Config TDMA parameters.
		satmac_par_config();
	}
	//InstallInternetStack
    // Install the IP stack on the UEs
    NS_LOG_INFO ("Installing IP stack...");
    InternetStackHelper internet;
    internet.Install (allNodesCon);

    Ipv4AddressHelper addressAdhocData;
    addressAdhocData.SetBase("10.1.0.0", "255.255.0.0");
    tdmaIpInterfaces = addressAdhocData.Assign (tdmaDataDevices);

    // 为 CSMA 设备手动分配与 TDMA 相同的 IP 地址
    	for (uint32_t i = 0; i < allNodesCon.GetN(); ++i)
    	{
    	    Ptr<Node> node = allNodesCon.Get(i);

    	    // 获取 TDMA 接口的 IP 地址
    	    Ipv4Address tdmaIp = tdmaIpInterfaces.GetAddress(i);

    	    // 获取节点的 Ipv4 对象
    	    Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();
    	    Ptr<NetDevice> csmaDevice = csmaDataDevices.Get(i);

    	    // 获取 CSMA 设备的接口索引
    	    int32_t ifIndex = ipv4->GetInterfaceForDevice(csmaDevice);
    	    if (ifIndex == -1)
    	    {
    	        ifIndex = ipv4->AddInterface(csmaDevice);
    	    }

    	    // 为 CSMA 设备分配与 TDMA 相同的 IP 地址
    	    Ipv4InterfaceAddress ipv4Addr = Ipv4InterfaceAddress(tdmaIp, Ipv4Mask("255.255.0.0"));
    	    ipv4->AddAddress(ifIndex, ipv4Addr);
    	    ipv4->SetMetric(ifIndex, 1); // 可以根据需要设置优先级
    	    ipv4->SetUp(ifIndex);
    	}

    	for (NodeContainer::Iterator i = allNodesCon.Begin(); i != allNodesCon.End(); ++i) {
    	    Ptr<Node> node = *i;
    	    // 获取当前节点的TDMA和CSMA设备

    	    Ptr<WifiNetDevice> tdmaDevice = DynamicCast<WifiNetDevice>(tdmaDataDevices.Get(i - allNodesCon.Begin()));
    	    Ptr<WifiNetDevice> csmaDevice = DynamicCast<WifiNetDevice>(csmaDataDevices.Get(i - allNodesCon.Begin()));
    	    NS_ASSERT(tdmaDevice != nullptr);
    	    NS_ASSERT(csmaDevice != nullptr);
    	    // 创建并初始化 MacLayerController
    	    Ptr<MacLayerController> macController = CreateObject<MacLayerController>();
    	    macController->Initialize(tdmaDevice, csmaDevice, node);
    	    node->AggregateObject(macController);
    	    // 打印调试信息
    	    //std::cout << "Node ID: " << node->GetId() << " MacLayerController: " << macController << std::endl;
    	}



    // Create Ns2MobilityHelper with the specified trace log file as parameter
//    Ns2MobilityHelper ns2 = Ns2MobilityHelper (m_traceFile);
//    ns2.Install (); // configure movements for each node, while reading trace file

    if (IsSmallStaticScenario ())
      {
        InstallSmallStaticMobility ();
      }
    else if (IsCarlaScenario ())
      {
        InstallCarlaPlaceholderMobility ();
      }
    else
      {
        InstallTraceMobility ();
      }

    if (!bldgFile.empty()) {
        NS_FATAL_ERROR("Legacy obstacle Topology support is not migrated yet; run without --buildingfile for the SATMAC/WAVE reproduction path.");
    }

    //if (!m_tdma_enable) {

          int chAccessMode = 0;
          m_txSafetyRanges.resize (1, 0);
          m_txSafetyRanges[0] = pdrRangeMeters;

	  m_waveBsmHelper.GetWaveBsmStats ()->SetLogging (0);
	  m_waveBsmHelper.GetAperiodicStats ()->SetLogging (0);
	  m_waveBsmHelper.SetAttribute ("EnableAperiodicTraffic",
	                               BooleanValue (g_enableAperiodicTraffic));
	  m_waveBsmHelper.SetAttribute ("AperiodicBaseInterval",
	                               TimeValue (MilliSeconds (g_aperiodicBaseIntervalMs)));
	  m_waveBsmHelper.SetAttribute ("AperiodicExponentialMean",
	                               TimeValue (MilliSeconds (g_aperiodicExponentialMeanMs)));
	  m_waveBsmHelper.SetAttribute ("EnablePerceptionDemand",
    	                               BooleanValue (g_enablePerceptionDemand));
          m_waveBsmHelper.SetAttribute ("PerceptionRequiredSlots",
                                       UintegerValue (g_perceptionRequiredSlots));
    	  m_waveBsmHelper.SetAttribute ("PerceptionInterval",
    	                               TimeValue (MilliSeconds (g_perceptionIntervalMs)));
    	  m_waveBsmHelper.SetAttribute ("PerceptionFirstDelay",
    	                               TimeValue (MilliSeconds (g_perceptionFirstDelayMs)));
    	  // initially assume all nodes are not moving
    	  WaveBsmHelper::GetNodesMoving ().resize (numVeh, 1);

    	  if (testing)
			  m_waveBsmHelper.Install (tdmaIpInterfaces,
									   Seconds (simTime),
									   m_wavePacketSize,
									   Seconds (m_waveInterval),
									   // GPS accuracy (i.e, clock drift), in number of ns
									   m_gpsAccuracyNs,
									   m_txSafetyRanges,
									   chAccessMode,
									   // tx max delay before transmit, in ms
									   MilliSeconds (m_txMaxDelayMs));
    	  else
			  m_waveBsmHelper.Install (tdmaIpInterfaces,
									   Seconds (simTime),
									   m_wavePacketSize,
									   Seconds (m_waveInterval),
									   // GPS accuracy (i.e, clock drift), in number of ns
									   m_gpsAccuracyNs,
									   m_txSafetyRanges,
									   chAccessMode,
									   // tx max delay before transmit, in ms
									   MilliSeconds (m_txMaxDelayMs));

          // Helper安装完成、Simulator::Run之前，设置各节点应用的固定需求类型。
          if (!g_perceptionTypeRatios.empty ())
            for (uint32_t i=0; i<allNodesCon.GetN (); ++i)
              {
                uint32_t configured=0;
                for (uint32_t j=0; j<allNodesCon.Get(i)->GetNApplications (); ++j)
                  {
                    auto app=DynamicCast<BsmApplication> (allNodesCon.Get(i)->GetApplication(j));
                    if (app) { app->SetAttribute ("PerceptionRequiredSlots", UintegerValue(g_perceptionSlotsByNode.at(i))); ++configured; }
                  }
                NS_ABORT_MSG_IF(configured!=1, "Expected one BsmApplication per node");
              }

    	  // fix random number streams
    	  m_streamIndex += m_waveBsmHelper.AssignStreams (allNodesCon, m_streamIndex);

          g_perceptionSatmacs.clear ();
          g_perceptionSatmacs.resize (allNodesCon.GetN ());
	          for (uint32_t i = 0; i < allNodesCon.GetN (); ++i)
	            {
	              Ptr<WifiNetDevice> tdmaDevice =
	                DynamicCast<WifiNetDevice> (tdmaDataDevices.Get (i));
              Ptr<OcbWifiMac> tdmaMac =
                tdmaDevice ? DynamicCast<OcbWifiMac> (tdmaDevice->GetMac ()) : 0;
              if (tdmaMac != 0)
                {
                  tdmaMac->ConfigureTdmaSlotGroup (slotgroup_ena,
                                                   adj_ena_sg,
                                                   adjRatio_low_sg,
                                                   adjRatio_high_sg);
                  tdmaMac->InitialTdma ();
                }
              Ptr<TdmaSatmac> satmac =
                tdmaMac ? DynamicCast<TdmaSatmac> (tdmaMac->GetTdmaObject ()) : 0;
	              g_perceptionSatmacs[i] = satmac;
	              if (satmac != 0)
	                {
	                  satmac->SetPerceptionTwoHopReuseEnabled (
	                    g_enablePerceptionTwoHopReuse);
	                  satmac->SetPerceptionReadCallback (MakeCallback (&HandlePerceptionRead));
	                }
	            }

          InitializeCarlaPerceptionBinding ();


    //}

//    uint16_t application_port = 8000; // Application port to TX/RX
//    //Individual Socket Traffic Broadcast everyone
//    Ptr<Socket> host = Socket::CreateSocket(tdmaDataDevices.Get(0)->GetNode(),TypeId::LookupByName ("ns3::UdpSocketFactory"));
//    host->Bind(InetSocketAddress (tdmaIpInterfaces.GetAddress(0), application_port));
//    host->Connect(InetSocketAddress(tdmaIpInterfaces.GetAddress(1),application_port));
//    host->SetAllowBroadcast(true);
//    //host->ShutdownRecv();
//
//    Ptr<Socket> sink = Socket::CreateSocket(tdmaDataDevices.Get(1)->GetNode(),TypeId::LookupByName ("ns3::UdpSocketFactory"));
//    sink->Bind(InetSocketAddress (Ipv4Address::GetAny (), application_port));
//    sink->SetRecvCallback (MakeCallback (&ReceivePacket));

    //Ptr<TdmaSatmac> tdmaMac = DynamicCast<TdmaSatmac>( tdmaDataDevices.Get (0)->GetObject<WifiNetDevice> ()->GetMac () );

//    Ptr<NetDevice> t1 = tdmaDataDevices.Get (0);
//    Ptr<WifiNetDevice> t2 = t1->GetObject<WifiNetDevice> ();
//    Ptr<OcbWifiMac> t3 = DynamicCast<OcbWifiMac>(t2->GetMac ());
//    Ptr<TdmaSatmac> t4 = DynamicCast<TdmaSatmac> (t3->GetTdmaObject());
//    //t4->TraceConnectWithoutContext ("BCHTrace", MakeBoundCallback (&SidelinkV2xAnnouncementMacTrace, host));
//    t4->TraceConnectWithoutContext ("BCHTrace", MakeBoundCallback (&SidelinkV2xAnnouncementMacTrace, host));
//PhyRxCollisionDrop
}


void CheckThroughput ()
{
	/*
//  double wavePDR = 0.0;
	double pir_mean;
	int pir_max, pir_min;
	pir_mean = m_waveBsmHelper.GetWaveBsmStats ()->GetPIR(&pir_max, &pir_min);
	m_waveBsmHelper.GetWaveBsmStats ()->ResetRecvTimeMap();

	//std::cout << pir_mean << " " << pir_max << " " << pir_min << std::endl;

  int wavePktsSent = m_waveBsmHelper.GetWaveBsmStats ()->GetTxPktCount ();
  int wavePktsReceived = m_waveBsmHelper.GetWaveBsmStats ()->GetRxPktCount ();


  std::ofstream out (lpfoutfile.c_str (), std::ios::app);

//  NS_LOG_UNCOND ("At t=" << (Simulator::Now ()).GetSeconds () << "s BSM_PDR1=" << wavePDR1_2 );

  //LPF output format
  out << "m "<<(Simulator::Now ()).GetMilliSeconds ()<<" t["<<0<<"] _"<<0<<
  	"_ DDD " <<wavePktsSent<<" "<<wavePktsReceived<<" "<<
  	0<<" "<<0<<" "<<0<<" "<<0
	<<" "<<"x:" << 0 <<" "<<"y"<< 0 <<" "<<0  << " "
	<< pir_mean << " " << pir_max << " " << pir_min << std::endl;

  out.close ();


  m_waveBsmHelper.GetWaveBsmStats ()->SetRxPktCount (0);
  m_waveBsmHelper.GetWaveBsmStats ()->SetTxPktCount (0);
  for (int index = 1; index <= 1; index++)
    {
      m_waveBsmHelper.GetWaveBsmStats ()->SetExpectedRxPktCount (index, 0);
      m_waveBsmHelper.GetWaveBsmStats ()->SetRxPktInRangeCount (index, 0);
    }

//  double currentTime = (Simulator::Now ()).GetSeconds ();
//  if (currentTime <= (double) m_cumulativeBsmCaptureStart)
//    {
//      for (int index = 1; index <= 10; index++)
//        {
//          m_waveBsmHelper.GetWaveBsmStats ()->ResetTotalRxPktCounts (index);
//        }
//    }

  Simulator::Schedule (Seconds (1), &CheckThroughput);

  */
}

#endif // ISAC_PURE_TDMA_BASELINE
