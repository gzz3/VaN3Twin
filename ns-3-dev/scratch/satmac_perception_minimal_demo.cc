
/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/wave-module.h"
#include "ns3/wifi-80211p-helper.h"
#include "ns3/wave-mac-helper.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/tdma-satmac.h"
#include "ns3/MacLayerController.h"
#include "ns3/AperiodicTag.h"
#include "ns3/bsm-timetag.h"
#include "ns3/carla.grpc.pb.h"
#include "google/protobuf/empty.pb.h"
#include "grpcpp/grpcpp.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("SatmacPerceptionMinimalDemo");

namespace
{

class DemoPacketTag : public Tag
{
public:
  DemoPacketTag ()
    : m_flow (0),
      m_sender (0),
      m_sequence (0)
  {
  }

  static TypeId GetTypeId (void)
  {
    static TypeId tid = TypeId ("ns3::DemoPacketTag")
      .SetParent<Tag> ()
      .AddConstructor<DemoPacketTag> ();
    return tid;
  }

  TypeId GetInstanceTypeId (void) const override
  {
    return GetTypeId ();
  }

  uint32_t GetSerializedSize (void) const override
  {
    return 4;
  }

  void Serialize (TagBuffer i) const override
  {
    i.WriteU8 (m_flow);
    i.WriteU8 (m_sender);
    i.WriteU16 (m_sequence);
  }

  void Deserialize (TagBuffer i) override
  {
    m_flow = i.ReadU8 ();
    m_sender = i.ReadU8 ();
    m_sequence = i.ReadU16 ();
  }

  void Print (std::ostream& os) const override
  {
    os << "flow=" << static_cast<uint32_t> (m_flow)
       << " sender=" << static_cast<uint32_t> (m_sender)
       << " seq=" << m_sequence;
  }

  void Set (uint8_t flow, uint8_t sender, uint16_t sequence)
  {
    m_flow = flow;
    m_sender = sender;
    m_sequence = sequence;
  }

  uint8_t GetFlow (void) const
  {
    return m_flow;
  }

  uint8_t GetSender (void) const
  {
    return m_sender;
  }

  uint16_t GetSequence (void) const
  {
    return m_sequence;
  }

private:
  uint8_t m_flow;
  uint8_t m_sender;
  uint16_t m_sequence;
};

struct DemoCommCounters
{
  std::vector<uint32_t> appTx;
  std::vector<uint32_t> appTxFailed;
  std::vector<uint32_t> appRx;
  std::vector<std::vector<uint32_t>> linkRx;
  std::vector<std::vector<uint16_t>> sentSeq;
  std::vector<std::vector<int64_t>> sentTimeUs;
  std::vector<std::vector<std::vector<uint16_t>>> rxSeq;
};

struct DemoTrafficFlow
{
  const char* label = "";
  Ipv4InterfaceContainer interfaces;
  Ipv4InterfaceContainer alternateInterfaces;
  std::vector<Ptr<Socket>> txSockets;
  std::vector<Ptr<Socket>> csmaTxSockets;
  std::vector<Ptr<Socket>> rxSockets;
  DemoCommCounters counters;
  uint32_t packetSize = 200;
  uint32_t packetCount = 1;
  Time packetInterval = MilliSeconds (1);
  bool aperiodic = false;
  bool variablePacketSize = false;
  bool randomInterval = false;
  Time aperiodicBaseInterval = MilliSeconds (50);
  Time aperiodicExponentialMean = MilliSeconds (50);
  Time stopTime = Seconds (0);
  Ptr<UniformRandomVariable> packetSizeRv;
  Ptr<ExponentialRandomVariable> intervalRv;
};

DemoTrafficFlow g_periodic;
DemoTrafficFlow g_aperiodic;
std::map<std::string, uint32_t> g_phyTxBegin;
std::map<std::string, uint32_t> g_phyRxDrop;
std::map<std::string, std::map<std::string, uint32_t>> g_phyRxDropReasons;
std::map<std::string, std::map<uint32_t, std::map<std::string, uint32_t>>> g_phyRxDropReasonsByReceiver;
std::vector<uint32_t> g_activeDemoNodes;
std::vector<Ptr<TdmaSatmac>> g_activeSatmacs;
bool g_printMissingPackets = false;
bool g_printValidationDetails = false;
double g_expectedNeighborRangeMeters = 60.0;
uint32_t g_perceptionRequestsPerNode = 1;
std::string g_perceptionDemandMode = "periodic";
uint32_t g_expectedPerceptionRequests = 0;

struct CarlaBindingInfo
{
  uint32_t demoNode = 0;
  int sti = -1;
  Vector ns3Position;
};

struct CarlaMobilityBinding
{
  uint32_t demoNode = 0;
  int sti = -1;
  int vehicleId = -1;
  Vector initialNs3Position;
  Vector initialCarlaPosition;
};

std::string
FormatVector (double x, double y, double z)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision (2)
      << x << "," << y << "," << z;
  return oss.str ();
}

double
PlanarDistance (double x1, double y1, double x2, double y2)
{
  const double dx = x1 - x2;
  const double dy = y1 - y2;
  return std::sqrt (dx * dx + dy * dy);
}

std::string
FormatDouble (double value)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision (2) << value;
  return oss.str ();
}

class SatmacCarlaPerceptionClient
{
public:
  SatmacCarlaPerceptionClient (bool enabled,
                               const std::string& grpcHost,
                               uint32_t grpcPort,
                               uint32_t tickMs)
    : m_enabled (enabled),
      m_grpcHost (grpcHost),
      m_grpcPort (grpcPort),
      m_tickMs (tickMs),
      m_stepOk (0),
      m_stepFail (0),
      m_readOk (0),
      m_readFail (0),
      m_lastRadarTimestampMs (-1),
      m_lastDetectionCount (0),
      m_sceneBaseInitialized (false),
      m_sceneBaseNs3X (0.0),
      m_sceneBaseNs3Y (0.0),
      m_sceneBaseCarlaX (0.0),
      m_sceneBaseCarlaY (0.0),
      m_mobilityUpdateCount (0),
      m_mobilityFailCount (0),
      m_lastMobilitySyncTimeMs (-1),
      m_maxPlanarSyncShiftM (0.0)
  {
  }

  bool IsEnabled () const
  {
    return m_enabled;
  }

  bool Initialize (const std::vector<CarlaBindingInfo>& demoNodeToSti)
  {
    std::cout << "[CARLA-CONFIG]"
              << " enabled=" << (m_enabled ? 1 : 0)
              << " grpc=" << m_grpcHost << ":" << m_grpcPort
              << " tickMs=" << m_tickMs
              << " expectedVehicles=" << demoNodeToSti.size ()
              << std::endl;

    if (!m_enabled)
      {
        return true;
      }

    std::ostringstream target;
    target << m_grpcHost << ":" << m_grpcPort;
    auto channel = grpc::CreateChannel (target.str (), grpc::InsecureChannelCredentials ());
    m_stub = carla::CarlaAdapter::NewStub (channel);

    if (!AdvanceWorld ())
      {
        return false;
      }

    google::protobuf::Empty empty;
    grpc::ClientContext actorsContext;
    actorsContext.set_deadline (std::chrono::system_clock::now () +
                                std::chrono::seconds (2));
    carla::ActorIds actors;
    grpc::Status actorsStatus = m_stub->GetManagedActorsIds (&actorsContext, empty, &actors);
    if (!actorsStatus.ok ())
      {
        std::cerr << "[CARLA-BIND] result=fail reason=GetManagedActorsIds error="
                  << actorsStatus.error_message () << std::endl;
        return false;
      }

    if (actors.actorid_size () < static_cast<int> (demoNodeToSti.size ()))
      {
        std::cerr << "[CARLA-BIND] result=fail reason=insufficient-vehicles"
                  << " available=" << actors.actorid_size ()
                  << " required=" << demoNodeToSti.size ()
                  << std::endl;
        return false;
      }

    m_mobilityBindings.clear ();
    m_mobilityUpdateCount = 0;
    m_mobilityFailCount = 0;
    m_lastMobilitySyncTimeMs = -1;
    m_maxPlanarSyncShiftM = 0.0;

    for (std::size_t i = 0; i < demoNodeToSti.size (); ++i)
      {
        const CarlaBindingInfo& binding = demoNodeToSti[i];
        uint32_t demoNode = binding.demoNode;
        int sti = binding.sti;
        int vehicleId = actors.actorid (static_cast<int> (i));
        m_stiToVehicleId[sti] = vehicleId;
        if (g_printValidationDetails)
          {
            std::cout << "[CARLA-BIND]"
                      << " demoNode=" << demoNode
                      << " sti=" << sti
                      << " vehicleId=" << vehicleId
                      << " result=ok"
                      << std::endl;
          }
        PrintSceneBinding (binding, vehicleId, i == 0);
      }

    return true;
  }

  void StartWorldTick ()
  {
    if (!m_enabled || m_tickMs == 0)
      {
        return;
      }

    Simulator::Schedule (MilliSeconds (m_tickMs),
                         &SatmacCarlaPerceptionClient::TickWorld,
                         this);
  }

  void ReadRadarForSti (int sti, Time now)
  {
    if (!m_enabled || !m_stub)
      {
        return;
      }

    auto it = m_stiToVehicleId.find (sti);
    if (it == m_stiToVehicleId.end ())
      {
        ++m_readFail;
        if (g_printValidationDetails)
          {
            std::cout << "[CARLA-READ]"
                      << " tMs=" << now.GetMilliSeconds ()
                      << " sti=" << sti
                      << " result=fail"
                      << " reason=no-vehicle-binding"
                      << std::endl;
          }
        return;
      }

    carla::Number request;
    request.set_num (it->second);
    carla::RadarData radarData;
    grpc::ClientContext radarContext;
    radarContext.set_deadline (std::chrono::system_clock::now () +
                               std::chrono::seconds (2));
    grpc::Status radarStatus = m_stub->GetRadarData (&radarContext, request, &radarData);
    if (!radarStatus.ok ())
      {
        ++m_readFail;
        if (g_printValidationDetails)
          {
            std::cout << "[CARLA-READ]"
                      << " tMs=" << now.GetMilliSeconds ()
                      << " sti=" << sti
                      << " vehicleId=" << it->second
                      << " result=fail"
                      << " error=" << radarStatus.error_message ()
                      << std::endl;
          }
        return;
      }

    ++m_readOk;
    m_lastRadarTimestampMs = radarData.timestamp ();
    m_lastDetectionCount = radarData.detections_size ();
    if (g_printValidationDetails)
      {
        std::cout << "[CARLA-READ]"
                  << " tMs=" << now.GetMilliSeconds ()
                  << " sti=" << sti
                  << " vehicleId=" << it->second
                  << " carlaTsMs=" << m_lastRadarTimestampMs
                  << " detections=" << m_lastDetectionCount
                  << " result=ok"
                  << std::endl;
      }
  }

  void PrintSummary () const
  {
    std::cout << "[CARLA-SUMMARY]"
              << " enabled=" << (m_enabled ? 1 : 0)
              << " vehicles=" << m_stiToVehicleId.size ()
              << " stepOk=" << m_stepOk
              << " stepFail=" << m_stepFail
              << " readOk=" << m_readOk
              << " readFail=" << m_readFail
              << " lastRadarTsMs=" << m_lastRadarTimestampMs
              << " lastDetections=" << m_lastDetectionCount
              << " mobilitySync=" << (m_enabled && !m_mobilityBindings.empty () ? 1 : 0)
              << " mobilityBindings=" << m_mobilityBindings.size ()
              << " mobilityUpdates=" << m_mobilityUpdateCount
              << " mobilityFailed=" << m_mobilityFailCount
              << " lastMobilitySyncMs=" << m_lastMobilitySyncTimeMs
              << " maxPlanarShiftM=" << FormatDouble (m_maxPlanarSyncShiftM)
              << std::endl;
  }

  bool HasSuccessfulRead () const
  {
    return m_readOk > 0 && m_readFail == 0;
  }

  void Finish ()
  {
    if (!m_enabled || !m_stub)
      {
        return;
      }

    google::protobuf::Empty request;
    google::protobuf::Empty response;
    grpc::ClientContext finishContext;
    finishContext.set_deadline (std::chrono::system_clock::now () +
                                std::chrono::seconds (2));
    grpc::Status finishStatus = m_stub->Finish (&finishContext, request, &response);
    std::cout << "[CARLA-FINISH]"
              << " result=" << (finishStatus.ok () ? "ok" : "fail");
    if (!finishStatus.ok ())
      {
        std::cout << " error=" << finishStatus.error_message ();
      }
    std::cout << std::endl;
  }

private:
  void PrintSceneBinding (const CarlaBindingInfo& binding,
                          int vehicleId,
                          bool firstBinding)
  {
    if (!m_stub)
      {
        return;
      }

    carla::Number actorRequest;
    actorRequest.set_num (vehicleId);
    carla::Vehicle vehicle;
    grpc::ClientContext actorContext;
    actorContext.set_deadline (std::chrono::system_clock::now () +
                               std::chrono::seconds (2));
    grpc::Status actorStatus =
      m_stub->GetManagedActorById (&actorContext, actorRequest, &vehicle);
    if (!actorStatus.ok ())
      {
        if (g_printValidationDetails)
          {
            std::cout << "[SCENE-BIND]"
                      << " demoNode=" << binding.demoNode
                      << " sti=" << binding.sti
                      << " carlaVehicleId=" << vehicleId
                      << " result=fail"
                      << " reason=GetManagedActorById"
                      << " error=" << actorStatus.error_message ()
                      << std::endl;
          }
        return;
      }

    if (firstBinding)
      {
        m_sceneBaseInitialized = true;
        m_sceneBaseNs3X = binding.ns3Position.x;
        m_sceneBaseNs3Y = binding.ns3Position.y;
        m_sceneBaseCarlaX = vehicle.location ().x ();
        m_sceneBaseCarlaY = vehicle.location ().y ();
      }

    const double ns3RelativeM =
      m_sceneBaseInitialized
        ? PlanarDistance (binding.ns3Position.x,
                          binding.ns3Position.y,
                          m_sceneBaseNs3X,
                          m_sceneBaseNs3Y)
        : 0.0;
    const double carlaRelativeM =
      m_sceneBaseInitialized
        ? PlanarDistance (vehicle.location ().x (),
                          vehicle.location ().y (),
                          m_sceneBaseCarlaX,
                          m_sceneBaseCarlaY)
        : 0.0;

    if (g_printValidationDetails)
      {
        std::cout << "[SCENE-BIND]"
                  << " demoNode=" << binding.demoNode
                  << " sti=" << binding.sti
                  << " carlaVehicleId=" << vehicleId
                  << " ns3Pos=(" << FormatVector (binding.ns3Position.x,
                                                   binding.ns3Position.y,
                                                   binding.ns3Position.z) << ")"
                  << " ns3RelativeM=" << FormatDouble (ns3RelativeM)
                  << " carlaPos=(" << FormatVector (vehicle.location ().x (),
                                                     vehicle.location ().y (),
                                                     vehicle.location ().z ()) << ")"
                  << " carlaRelativeM=" << FormatDouble (carlaRelativeM)
                  << " result=ok"
                  << std::endl;
      }

    CarlaMobilityBinding mobilityBinding;
    mobilityBinding.demoNode = binding.demoNode;
    mobilityBinding.sti = binding.sti;
    mobilityBinding.vehicleId = vehicleId;
    mobilityBinding.initialNs3Position = binding.ns3Position;
    mobilityBinding.initialCarlaPosition = Vector (vehicle.location ().x (),
                                                   vehicle.location ().y (),
                                                   vehicle.location ().z ());
    m_mobilityBindings.push_back (mobilityBinding);
  }

  bool AdvanceWorld ()
  {
    if (!m_stub)
      {
        ++m_stepFail;
        return false;
      }

    google::protobuf::Empty empty;
    grpc::ClientContext stepContext;
    stepContext.set_deadline (std::chrono::system_clock::now () +
                              std::chrono::seconds (2));
    carla::Boolean stepResult;
    grpc::Status stepStatus = m_stub->ExecuteOneTimeStep (&stepContext, empty, &stepResult);
    if (!stepStatus.ok () || !stepResult.value ())
      {
        ++m_stepFail;
        std::cerr << "[CARLA-STEP] result=fail error="
                  << (stepStatus.ok () ? "step-returned-false" : stepStatus.error_message ())
                  << std::endl;
        return false;
      }

    ++m_stepOk;
    return true;
  }

  void TickWorld ()
  {
    if (!AdvanceWorld ())
      {
        Simulator::Stop ();
        return;
      }

    SyncMobilityFromCarla (Simulator::Now ());

    Simulator::Schedule (MilliSeconds (m_tickMs),
                         &SatmacCarlaPerceptionClient::TickWorld,
                         this);
  }

  void SyncMobilityFromCarla (Time now)
  {
    if (!m_enabled || !m_stub || m_mobilityBindings.empty ())
      {
        return;
      }

    for (const CarlaMobilityBinding& binding : m_mobilityBindings)
      {
        carla::Number actorRequest;
        actorRequest.set_num (binding.vehicleId);
        carla::Vehicle vehicle;
        grpc::ClientContext actorContext;
        actorContext.set_deadline (std::chrono::system_clock::now () +
                                   std::chrono::seconds (2));
        grpc::Status actorStatus =
          m_stub->GetManagedActorById (&actorContext, actorRequest, &vehicle);
        if (!actorStatus.ok ())
          {
            ++m_mobilityFailCount;
            continue;
          }

        Ptr<Node> node = NodeList::GetNode (binding.demoNode);
        Ptr<MobilityModel> mobility = node ? node->GetObject<MobilityModel> () : nullptr;
        if (!mobility)
          {
            ++m_mobilityFailCount;
            continue;
          }

        const double carlaDx = vehicle.location ().x () - binding.initialCarlaPosition.x;
        const double carlaDy = vehicle.location ().y () - binding.initialCarlaPosition.y;
        const Vector newNs3Position (binding.initialNs3Position.x + carlaDx,
                                     binding.initialNs3Position.y + carlaDy,
                                     binding.initialNs3Position.z);
        mobility->SetPosition (newNs3Position);

        const double planarShift =
          PlanarDistance (newNs3Position.x,
                          newNs3Position.y,
                          binding.initialNs3Position.x,
                          binding.initialNs3Position.y);
        m_maxPlanarSyncShiftM = std::max (m_maxPlanarSyncShiftM, planarShift);
        ++m_mobilityUpdateCount;
      }

    m_lastMobilitySyncTimeMs = now.GetMilliSeconds ();
  }

private:
  bool m_enabled;
  std::string m_grpcHost;
  uint32_t m_grpcPort;
  uint32_t m_tickMs;
  std::unique_ptr<carla::CarlaAdapter::Stub> m_stub;
  std::map<int, int> m_stiToVehicleId;
  uint32_t m_stepOk;
  uint32_t m_stepFail;
  uint32_t m_readOk;
  uint32_t m_readFail;
  int64_t m_lastRadarTimestampMs;
  uint32_t m_lastDetectionCount;
  bool m_sceneBaseInitialized;
  double m_sceneBaseNs3X;
  double m_sceneBaseNs3Y;
  double m_sceneBaseCarlaX;
  double m_sceneBaseCarlaY;
  std::vector<CarlaMobilityBinding> m_mobilityBindings;
  uint32_t m_mobilityUpdateCount;
  uint32_t m_mobilityFailCount;
  int64_t m_lastMobilitySyncTimeMs;
  double m_maxPlanarSyncShiftM;
};

std::unique_ptr<SatmacCarlaPerceptionClient> g_carlaClient;

void
OnPerceptionRead (int nodeId, Time now)
{
  if (g_carlaClient && g_carlaClient->IsEnabled ())
    {
      g_carlaClient->ReadRadarForSti (nodeId, now);
      return;
    }

  if (g_printValidationDetails)
    {
      std::cout << "[PERCEPTION-READ] tMs=" << now.GetMilliSeconds ()
                << " sti=" << nodeId
                << " result=executed" << std::endl;
    }
}

Ptr<TdmaSatmac>
GetSatmac (Ptr<Node> node)
{
  Ptr<WifiNetDevice> wifi = DynamicCast<WifiNetDevice> (node->GetDevice (0));
  Ptr<OcbWifiMac> mac = wifi ? DynamicCast<OcbWifiMac> (wifi->GetMac ()) : nullptr;
  return mac ? DynamicCast<TdmaSatmac> (mac->GetTdmaObject ()) : nullptr;
}

void
InitializeCommCounters (DemoCommCounters& counters, uint32_t nodeCount)
{
  counters.appTx.assign (nodeCount, 0);
  counters.appTxFailed.assign (nodeCount, 0);
  counters.appRx.assign (nodeCount, 0);
  counters.linkRx.assign (nodeCount, std::vector<uint32_t> (nodeCount, 0));
  counters.sentSeq.assign (nodeCount, std::vector<uint16_t> ());
  counters.sentTimeUs.assign (nodeCount, std::vector<int64_t> ());
  counters.rxSeq.assign (
    nodeCount,
    std::vector<std::vector<uint16_t>> (nodeCount, std::vector<uint16_t> ()));
}

int32_t
FindNodeByAddress (const Ipv4InterfaceContainer& interfaces, Ipv4Address address)
{
  for (uint32_t i = 0; i < interfaces.GetN (); ++i)
    {
      if (interfaces.GetAddress (i) == address)
        {
          return static_cast<int32_t> (i);
        }
    }
  return -1;
}

std::string
MakePacketKey (uint8_t flow, uint8_t sender, uint16_t sequence)
{
  std::ostringstream oss;
  oss << static_cast<uint32_t> (flow)
      << ":" << static_cast<uint32_t> (sender)
      << ":" << sequence;
  return oss.str ();
}

std::string
MakePacketKey (const DemoPacketTag& tag)
{
  return MakePacketKey (tag.GetFlow (), tag.GetSender (), tag.GetSequence ());
}

std::string
FormatActiveNodeList (uint32_t activeNodeCount)
{
  std::ostringstream oss;
  for (uint32_t i = 1; i <= activeNodeCount; ++i)
    {
      if (i > 1)
        {
          oss << ",";
        }
      oss << i;
    }
  return oss.str ();
}

void
PhyTxBeginTrace (bool tdma, uint32_t nodeId, Ptr<const Packet> packet, double txPowerW)
{
  (void) tdma;
  (void) nodeId;
  (void) txPowerW;
  DemoPacketTag tag;
  if (packet && packet->PeekPacketTag (tag))
    {
      g_phyTxBegin[MakePacketKey (tag)]++;
    }
}

void
PhyRxDropTrace (bool tdma,
                uint32_t nodeId,
                Ptr<const Packet> packet,
                WifiPhyRxfailureReason reason)
{
  (void) tdma;
  (void) nodeId;
  DemoPacketTag tag;
  if (packet && packet->PeekPacketTag (tag))
    {
      std::string key = MakePacketKey (tag);
      g_phyRxDrop[key]++;
      std::ostringstream reasonText;
      reasonText << reason;
      g_phyRxDropReasons[key][reasonText.str ()]++;
      g_phyRxDropReasonsByReceiver[key][nodeId][reasonText.str ()]++;
    }
}

void
ReceiveDemoPacket (DemoTrafficFlow* flow,
                   uint32_t receiver,
                   Ptr<Socket> socket)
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
      int32_t sender = FindNodeByAddress (flow->interfaces, source);
      if (sender < 0)
        {
          sender = FindNodeByAddress (flow->alternateInterfaces, source);
        }
      if (sender < 0 || static_cast<uint32_t> (sender) == receiver)
        {
          continue;
        }

      flow->counters.appRx[receiver]++;
      flow->counters.linkRx[receiver][static_cast<uint32_t> (sender)]++;

      DemoPacketTag demoTag;
      if (packet->PeekPacketTag (demoTag))
        {
          flow->counters.rxSeq[receiver][static_cast<uint32_t> (sender)].push_back (
            demoTag.GetSequence ());
        }
    }
}

uint32_t
GetNextPacketSize (DemoTrafficFlow* flow)
{
  if (flow->aperiodic && flow->variablePacketSize)
    {
      NS_ASSERT (flow->packetSizeRv != 0);
      return 200 * (flow->packetSizeRv->GetInteger (0, 5) + 1);
    }

  return flow->packetSize;
}

Time
GetNextPacketInterval (DemoTrafficFlow* flow)
{
  if (flow->aperiodic && flow->randomInterval)
    {
      NS_ASSERT (flow->intervalRv != 0);
      double meanMs = flow->aperiodicExponentialMean.GetMilliSeconds ();
      double exponentialMs = meanMs > 0.0
                               ? flow->intervalRv->GetValue (meanMs, 0.0)
                               : 0.0;
      return flow->aperiodicBaseInterval + MilliSeconds (exponentialMs);
    }

  return flow->packetInterval;
}

void
SendDemoPacket (DemoTrafficFlow* flow,
                uint32_t sender,
                uint32_t sequence)
{
  if (!flow->stopTime.IsZero () && Simulator::Now () >= flow->stopTime)
    {
      return;
    }

  if (sender >= flow->txSockets.size () || !flow->txSockets[sender])
    {
      return;
    }

  uint32_t packetSize = GetNextPacketSize (flow);
  Ptr<Packet> packet = Create<Packet> (packetSize);
  bool currentlyInCsmaWindow = false;
  Ptr<Socket> sendSocket = flow->txSockets[sender];
  Ptr<Node> node = NodeList::GetNode (sender);
  Ptr<MacLayerController> controller = node ? node->GetObject<MacLayerController> () : nullptr;
  if (controller && controller->GetCurrentDevice () == controller->GetCsmaDevice ())
    {
      currentlyInCsmaWindow = true;
      if (flow->aperiodic && sender < flow->csmaTxSockets.size () &&
          flow->csmaTxSockets[sender])
        {
          sendSocket = flow->csmaTxSockets[sender];
        }
    }

  DemoPacketTag demoTag;
  demoTag.Set (flow->aperiodic ? 2 : 1,
               static_cast<uint8_t> (sender),
               static_cast<uint16_t> (sequence));
  packet->AddPacketTag (demoTag);
  BsmTimeTag timeTag;
  timeTag.setSendingTimeUs (Simulator::Now ().GetMicroSeconds ());
  packet->AddPacketTag (timeTag);
  if (flow->aperiodic)
    {
      AperiodicTag aperiodicTag;
      packet->AddPacketTag (aperiodicTag);
    }

  bool temporarilyEnabledTdmaIngress = false;
  if (!flow->aperiodic && currentlyInCsmaWindow && controller)
    {
      controller->GetTdmaDevice ()->SetSendEnabled (true);
      temporarilyEnabledTdmaIngress = true;
    }

  int sent = sendSocket->Send (packet);

  if (temporarilyEnabledTdmaIngress)
    {
      controller->GetTdmaDevice ()->SetSendEnabled (false);
    }
  if (sent == static_cast<int> (packetSize))
    {
      flow->counters.appTx[sender]++;
      flow->counters.sentSeq[sender].push_back (static_cast<uint16_t> (sequence));
      if (flow->counters.sentTimeUs[sender].size () <= sequence)
        {
          flow->counters.sentTimeUs[sender].resize (sequence + 1, -1);
        }
      flow->counters.sentTimeUs[sender][sequence] =
        Simulator::Now ().GetMicroSeconds ();
    }
  else
    {
      flow->counters.appTxFailed[sender]++;
    }

  if (sequence + 1 < flow->packetCount)
    {
      Time nextInterval = GetNextPacketInterval (flow);
      if (flow->stopTime.IsZero () || Simulator::Now () + nextInterval < flow->stopTime)
        {
          Simulator::Schedule (nextInterval,
                               &SendDemoPacket,
                               flow,
                               sender,
                               sequence + 1);
        }
    }
}

void
TriggerPerception (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      if (g_printValidationDetails)
        {
          std::cout << "[PERCEPTION-REQUEST] demoNode=" << nodeId
                    << " result=no-satmac" << std::endl;
        }
      return;
    }

  const int sti = satmac->GetGlobalSti ();
  bool accepted = satmac->RequestPerception ();

  if (g_printValidationDetails)
    {
      std::cout << "[PERCEPTION-REQUEST] tMs=" << Simulator::Now ().GetMilliSeconds ()
                << " demoNode=" << nodeId
                << " sti=" << sti
                << " result=" << (accepted ? "accepted" : "rejected")
                << " queueDepth=" << satmac->GetPerceptionQueueDepth ()
                << std::endl;
    }
}

void
PrintPerceptionStats (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      return;
    }

  std::cout << "[RESOURCE] tMs=" << Simulator::Now ().GetMilliSeconds ()
            << " demoNode=" << nodeId
            << " sti=" << satmac->GetGlobalSti ()
            << " commSlot=" << satmac->GetCommunicationSlotNum ()
            << " perceptionSlot=" << satmac->GetPerceptionSlotNum ()
            << " perceptionValid=" << satmac->IsPerceptionSlotValid ()
            << " commType="
            << satmac->GetSlotResourceDemandType (satmac->GetCommunicationSlotNum ())
            << " percType="
            << satmac->GetSlotResourceDemandType (satmac->GetPerceptionSlotNum ())
            << " rxPercFiSlots=" << satmac->GetReceivedPerceptionFiSlotCount ()
            << " knownPercSlots=" << satmac->GetKnownPerceptionSlotCount ()
            << " requests=" << satmac->GetPerceptionRequestCount ()
            << " accepted=" << satmac->GetPerceptionAcceptCount ()
            << " executed=" << satmac->GetPerceptionExecuteCount ()
            << " queueDepth=" << satmac->GetPerceptionQueueDepth ()
            << " droppedFull=" << satmac->GetPerceptionDropQueueFullCount ()
            << " droppedTimeout=" << satmac->GetPerceptionDropTimeoutCount ()
            << " idleFrames=" << satmac->GetPerceptionIdleFrameCount ()
            << " holdFrames=" << satmac->GetPerceptionResourceHoldFrames ()
            << " released=" << satmac->GetPerceptionResourceReleaseCount ()
            << std::endl;
}

std::string
FormatMissingSequences (DemoTrafficFlow* flow, uint32_t receiver, uint32_t sender)
{
  std::ostringstream oss;
  bool first = true;
  for (uint16_t seq : flow->counters.sentSeq[sender])
    {
      const std::vector<uint16_t>& rxSeq = flow->counters.rxSeq[receiver][sender];
      if (std::find (rxSeq.begin (), rxSeq.end (), seq) != rxSeq.end ())
        {
          continue;
        }

      if (!first)
        {
          oss << ",";
        }
      first = false;
      oss << seq;
      if (seq < flow->counters.sentTimeUs[sender].size () &&
          flow->counters.sentTimeUs[sender][seq] >= 0)
        {
          oss << "@" << flow->counters.sentTimeUs[sender][seq] / 1000 << "ms";
        }
      uint8_t flowId = flow->aperiodic ? 2 : 1;
      std::string key = MakePacketKey (flowId, static_cast<uint8_t> (sender), seq);
      oss << "(phyTx=" << g_phyTxBegin[key]
          << ",phyDrop=" << g_phyRxDrop[key];
      auto reasonIt = g_phyRxDropReasons.find (key);
      if (reasonIt != g_phyRxDropReasons.end () && !reasonIt->second.empty ())
        {
          oss << ",reasons=";
          bool firstReason = true;
          for (const auto& reasonEntry : reasonIt->second)
            {
              if (!firstReason)
                {
                  oss << "|";
                }
              firstReason = false;
              oss << reasonEntry.first << ":" << reasonEntry.second;
            }
        }
      auto receiverReasonIt = g_phyRxDropReasonsByReceiver.find (key);
      if (receiverReasonIt != g_phyRxDropReasonsByReceiver.end ())
        {
          auto perReceiverIt = receiverReasonIt->second.find (receiver);
          if (perReceiverIt != receiverReasonIt->second.end () &&
              !perReceiverIt->second.empty ())
            {
              oss << ",rxNode" << receiver << "Reasons=";
              bool firstReason = true;
              for (const auto& reasonEntry : perReceiverIt->second)
                {
                  if (!firstReason)
                    {
                      oss << "|";
                    }
                  firstReason = false;
                  oss << reasonEntry.first << ":" << reasonEntry.second;
                }
            }
        }
      oss << ")";
    }

  return oss.str ();
}

double
GetDistanceSquaredBetweenDemoNodes (uint32_t a, uint32_t b);

void
PrintCommunicationSummary (DemoTrafficFlow* flow)
{
  uint32_t totalTx = 0;
  uint32_t totalTxFailed = 0;
  uint32_t totalRx = 0;
  uint64_t expectedRx = 0;
  uint64_t actualInRangeRx = 0;
  uint64_t missingInRangeRx = 0;
  uint64_t outOfRangeRx = 0;
  uint32_t expectedDirectedLinks = 0;
  const double rangeSq =
    g_expectedNeighborRangeMeters * g_expectedNeighborRangeMeters;

  for (uint32_t i = 1; i < flow->counters.appTx.size (); ++i)
    {
      totalTx += flow->counters.appTx[i];
      totalTxFailed += flow->counters.appTxFailed[i];
      totalRx += flow->counters.appRx[i];
    }

  std::map<uint32_t, uint64_t> expectedRxByReceiver;
  std::map<uint32_t, uint64_t> actualRxByReceiver;

  for (uint32_t receiver : g_activeDemoNodes)
    {
      for (uint32_t sender : g_activeDemoNodes)
        {
          if (receiver == sender)
            {
              continue;
            }

          const double distanceSq = GetDistanceSquaredBetweenDemoNodes (receiver, sender);
          if (distanceSq < 0.0)
            {
              continue;
            }

          const uint64_t tx = flow->counters.appTx[sender];
          const uint64_t rx = flow->counters.linkRx[receiver][sender];
          if (distanceSq <= rangeSq)
            {
              ++expectedDirectedLinks;
              expectedRx += tx;
              actualInRangeRx += rx;
              expectedRxByReceiver[receiver] += tx;
              actualRxByReceiver[receiver] += rx;
              if (rx < tx)
                {
                  missingInRangeRx += tx - rx;
                }
            }
          else
            {
              outOfRangeRx += rx;
            }

          if (g_printMissingPackets)
            {
              std::string missing = FormatMissingSequences (flow, receiver, sender);
              if (!missing.empty ())
                {
                  std::cout << "[" << flow->label << "-MISSING]"
                            << " receiver=" << receiver
                            << " sender=" << sender
                            << " seq=" << missing
                            << std::endl;
                }
            }
        }
    }

  const double pdr =
    expectedRx > 0
      ? std::min (100.0,
                  static_cast<double> (actualInRangeRx) /
                    static_cast<double> (expectedRx) * 100.0)
      : 0.0;
  const bool pass = expectedRx == actualInRangeRx &&
                    missingInRangeRx == 0 &&
                    outOfRangeRx == 0;

  std::cout << "[" << flow->label << "-SUMMARY]"
            << " tx=" << totalTx
            << " expectedRx=" << expectedRx
            << " rxInRange=" << actualInRangeRx
            << " missed=" << missingInRangeRx
            << " outOfRangeRx=" << outOfRangeRx
            << " pdr=" << FormatDouble (pdr) << "%"
            << " txFailed=" << totalTxFailed
            << " rxAll=" << totalRx
            << " expectedLinks=" << expectedDirectedLinks
            << " result=" << (pass ? "PASS" : "WARN")
            << std::endl;

  if (g_activeDemoNodes.size () <= 4)
    {
      for (uint32_t nodeId : g_activeDemoNodes)
        {
          const uint64_t nodeExpectedRx = expectedRxByReceiver[nodeId];
          const uint64_t nodeRx = actualRxByReceiver[nodeId];
          const uint64_t nodeMissed =
            nodeExpectedRx > nodeRx ? nodeExpectedRx - nodeRx : 0;
          const double nodePdr =
            nodeExpectedRx > 0
              ? std::min (100.0,
                          static_cast<double> (nodeRx) /
                            static_cast<double> (nodeExpectedRx) * 100.0)
              : 0.0;
          std::cout << "[" << flow->label << "-NODE]"
                    << " node=" << nodeId
                    << " tx=" << flow->counters.appTx[nodeId]
                    << " expectedRx=" << nodeExpectedRx
                    << " rxInRange=" << nodeRx
                    << " missed=" << nodeMissed
                    << " pdr=" << FormatDouble (nodePdr) << "%"
                    << std::endl;
        }
    }
}

double
GetDistanceSquaredBetweenDemoNodes (uint32_t a, uint32_t b)
{
  Ptr<Node> nodeA = NodeList::GetNode (a);
  Ptr<Node> nodeB = NodeList::GetNode (b);
  Ptr<MobilityModel> mobilityA = nodeA ? nodeA->GetObject<MobilityModel> () : nullptr;
  Ptr<MobilityModel> mobilityB = nodeB ? nodeB->GetObject<MobilityModel> () : nullptr;
  if (!mobilityA || !mobilityB)
    {
      return -1.0;
    }

  Vector posA = mobilityA->GetPosition ();
  Vector posB = mobilityB->GetPosition ();
  const double dx = posA.x - posB.x;
  const double dy = posA.y - posB.y;
  const double dz = posA.z - posB.z;
  return dx * dx + dy * dy + dz * dz;
}

[[maybe_unused]] void
PrintRangeRxCheck (DemoTrafficFlow* flow)
{
  const double rangeSq =
    g_expectedNeighborRangeMeters * g_expectedNeighborRangeMeters;
  uint64_t expectedRx = 0;
  uint64_t actualInRangeRx = 0;
  uint64_t missingInRangeRx = 0;
  uint64_t outOfRangeRx = 0;
  uint32_t expectedDirectedLinks = 0;

  for (uint32_t receiver : g_activeDemoNodes)
    {
      for (uint32_t sender : g_activeDemoNodes)
        {
          if (receiver == sender)
            {
              continue;
            }

          const double distanceSq = GetDistanceSquaredBetweenDemoNodes (receiver, sender);
          if (distanceSq < 0.0)
            {
              continue;
            }

          const uint64_t tx = flow->counters.appTx[sender];
          const uint64_t rx = flow->counters.linkRx[receiver][sender];
          if (distanceSq <= rangeSq)
            {
              ++expectedDirectedLinks;
              expectedRx += tx;
              actualInRangeRx += rx;
              if (rx < tx)
                {
                  missingInRangeRx += tx - rx;
                }
            }
          else
            {
              outOfRangeRx += rx;
            }
        }
    }

  bool pass = expectedRx == actualInRangeRx &&
              missingInRangeRx == 0 &&
              outOfRangeRx == 0;

  std::cout << "[CHECK-RANGE-RX]"
            << " flow=" << flow->label
            << " rangeM=" << g_expectedNeighborRangeMeters
            << " expectedLinks=" << expectedDirectedLinks
            << " expectedRx=" << expectedRx
            << " actualInRangeRx=" << actualInRangeRx
            << " missingInRangeRx=" << missingInRangeRx
            << " outOfRangeRx=" << outOfRangeRx
            << " result=" << (pass ? "PASS" : "WARN")
            << std::endl;
}

void
PrintSlotGroupSummary ()
{
  std::cout << "[CSMA-SUMMARY]"
            << " slotGroupHandlerEnter=" << TdmaSatmac::GetSlotGroupHandlerEnterCount ()
            << " slotGroupWindows=" << TdmaSatmac::GetSlotGroupStartCount ()
            << " tdmaToCsmaTransfers="
            << MacLayerController::GetTdmaToCsmaAperiodicTransferCount ()
            << std::endl;
}

void
PrintCarlaSummary ()
{
  if (g_carlaClient)
    {
      g_carlaClient->PrintSummary ();
    }
}

void
PrintFiPerceptionSummary (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      return;
    }

  std::cout << "[FI-PERCEPTION]"
            << " node=" << nodeId
            << " sti=" << satmac->GetGlobalSti ()
            << " known=" << satmac->GetKnownPerceptionSlotSummary ()
            << std::endl;
}

void
PrintPerceptionDemandSummary ()
{
  uint32_t requests = 0;
  uint32_t accepted = 0;
  uint32_t executed = 0;
  uint32_t queueDepth = 0;
  uint32_t droppedFull = 0;
  uint32_t droppedTimeout = 0;
  uint32_t released = 0;
  uint32_t validSlots = 0;
  uint32_t coveredNodes = 0;
  uint32_t duplicateSlots = 0;
  uint32_t commPercConflicts = 0;
  std::map<int, uint32_t> perceptionSlotOwnerCount;
  Time totalWait = Seconds (0);

  for (Ptr<TdmaSatmac> satmac : g_activeSatmacs)
    {
      if (!satmac)
        {
          continue;
        }

      requests += satmac->GetPerceptionRequestCount ();
      accepted += satmac->GetPerceptionAcceptCount ();
      executed += satmac->GetPerceptionExecuteCount ();
      queueDepth += satmac->GetPerceptionQueueDepth ();
      droppedFull += satmac->GetPerceptionDropQueueFullCount ();
      droppedTimeout += satmac->GetPerceptionDropTimeoutCount ();
      released += satmac->GetPerceptionResourceReleaseCount ();
      totalWait += satmac->GetPerceptionTotalWaitTime ();

      const bool hasValidSlot = satmac->IsPerceptionSlotValid ();
      if (hasValidSlot || satmac->GetPerceptionResourceReleaseCount () > 0)
        {
          ++coveredNodes;
        }
      if (hasValidSlot)
        {
          ++validSlots;
          const int perceptionSlot = satmac->GetPerceptionSlotNum ();
          perceptionSlotOwnerCount[perceptionSlot]++;
          if (satmac->GetCommunicationSlotNum () == perceptionSlot)
            {
              ++commPercConflicts;
            }
        }
    }

  for (const auto& entry : perceptionSlotOwnerCount)
    {
      if (entry.second > 1)
        {
          duplicateSlots += entry.second - 1;
        }
    }

  const uint32_t expectedRequests = g_expectedPerceptionRequests;
  const double avgWaitMs =
    executed > 0 ? static_cast<double> (totalWait.GetMicroSeconds ()) /
                     static_cast<double> (executed) / 1000.0
                 : 0.0;
  const bool periodicMode = g_perceptionDemandMode == "periodic";
  const bool allExecuted = executed == expectedRequests && queueDepth == 0;
  const bool tailPendingOk =
    periodicMode &&
    executed + queueDepth == expectedRequests &&
    queueDepth <= g_activeSatmacs.size ();
  const bool carlaOk =
    !g_carlaClient || !g_carlaClient->IsEnabled () || g_carlaClient->HasSuccessfulRead ();
  const bool pass = requests == expectedRequests &&
                    accepted == expectedRequests &&
                    droppedFull == 0 &&
                    droppedTimeout == 0 &&
                    coveredNodes == g_activeSatmacs.size () &&
                    commPercConflicts == 0 &&
                    duplicateSlots == 0 &&
                    carlaOk &&
                    (allExecuted || tailPendingOk);

  std::cout << "[PERCEPTION-SUMMARY]"
            << " mode=DEDICATED"
            << " demandMode=" << g_perceptionDemandMode
            << " activeNodes=" << g_activeSatmacs.size ()
            << " expectedRequests=" << expectedRequests
            << " requests=" << requests
            << " accepted=" << accepted
            << " executed=" << executed
            << " pending=" << queueDepth
            << " dropped=" << droppedFull + droppedTimeout
            << " droppedFull=" << droppedFull
            << " droppedTimeout=" << droppedTimeout
            << " released=" << released
            << " avgWaitMs=" << FormatDouble (avgWaitMs)
            << " validSlots=" << validSlots
            << " coveredNodes=" << coveredNodes
            << " duplicateSlots=" << duplicateSlots
            << " commPercConflicts=" << commPercConflicts
            << " carlaReadOk="
            << (g_carlaClient && g_carlaClient->IsEnabled ()
                  ? (g_carlaClient->HasSuccessfulRead () ? 1 : 0)
                  : -1)
            << " result=" << (pass ? "PASS" : "WARN")
            << std::endl;
}

void
PrintFinalCheck (Ptr<TdmaSatmac> satmac, int nodeId)
{
  if (!satmac)
    {
      return;
    }

  bool hasPerceptionSlot = satmac->IsPerceptionSlotValid ();
  bool commPercConflict =
    hasPerceptionSlot &&
    satmac->GetCommunicationSlotNum () == satmac->GetPerceptionSlotNum ();
  bool fiPerceptionKnown = satmac->GetReceivedPerceptionFiSlotCount () > 0;
  bool perceptionExecuted = satmac->GetPerceptionExecuteCount () > 0;
  bool perceptionResourceLifecycleOk =
    hasPerceptionSlot || satmac->GetPerceptionResourceReleaseCount () > 0;
  bool slotGroupTransferred =
    MacLayerController::GetTdmaToCsmaAperiodicTransferCount () > 0;
  bool pass =
    !commPercConflict &&
    fiPerceptionKnown &&
    perceptionExecuted &&
    perceptionResourceLifecycleOk &&
    slotGroupTransferred;
  if (g_carlaClient && g_carlaClient->IsEnabled ())
    {
      pass = pass && g_carlaClient->HasSuccessfulRead ();
    }

  std::cout << "[CHECK] node=" << nodeId
            << " result=" << (pass ? "PASS" : "FAIL")
            << " commPercConflict=" << (commPercConflict ? 1 : 0)
            << " fiPerceptionKnown=" << (fiPerceptionKnown ? 1 : 0)
            << " perceptionExecuted=" << (perceptionExecuted ? 1 : 0)
            << " perceptionResourceOk=" << (perceptionResourceLifecycleOk ? 1 : 0)
            << " perceptionReleased=" << satmac->GetPerceptionResourceReleaseCount ()
            << " slotGroupTransferred=" << (slotGroupTransferred ? 1 : 0)
            << " carlaReadOk="
            << (g_carlaClient && g_carlaClient->IsEnabled ()
                  ? (g_carlaClient->HasSuccessfulRead () ? 1 : 0)
                  : -1)
            << " periodicTx=" << g_periodic.counters.appTx[nodeId]
            << " periodicRx=" << g_periodic.counters.appRx[nodeId]
            << " aperiodicTx=" << g_aperiodic.counters.appTx[nodeId]
            << " aperiodicRx=" << g_aperiodic.counters.appRx[nodeId]
            << std::endl;
}

void
PrintGlobalResourceCheck ()
{
  uint32_t validPerceptionSlots = 0;
  uint32_t perceptionResourceCoveredNodes = 0;
  uint32_t releasedPerceptionResources = 0;
  uint32_t localCommPercConflicts = 0;
  uint32_t duplicatePerceptionSlots = 0;
  std::map<int, uint32_t> perceptionSlotOwnerCount;

  for (std::size_t i = 0; i < g_activeSatmacs.size (); ++i)
    {
      Ptr<TdmaSatmac> satmac = g_activeSatmacs[i];
      if (!satmac)
        {
          continue;
        }

      const bool hasValidPerceptionSlot = satmac->IsPerceptionSlotValid ();
      const uint32_t releaseCount = satmac->GetPerceptionResourceReleaseCount ();
      releasedPerceptionResources += releaseCount;
      if (hasValidPerceptionSlot || releaseCount > 0)
        {
          ++perceptionResourceCoveredNodes;
        }

      if (!hasValidPerceptionSlot)
        {
          continue;
        }

      ++validPerceptionSlots;
      const int perceptionSlot = satmac->GetPerceptionSlotNum ();
      perceptionSlotOwnerCount[perceptionSlot]++;

      if (satmac->GetCommunicationSlotNum () == perceptionSlot)
        {
          ++localCommPercConflicts;
        }
    }

  for (const auto& entry : perceptionSlotOwnerCount)
    {
      if (entry.second > 1)
        {
          duplicatePerceptionSlots += entry.second - 1;
        }
    }

  bool pass = perceptionResourceCoveredNodes == g_activeSatmacs.size () &&
              localCommPercConflicts == 0 &&
              duplicatePerceptionSlots == 0;

  std::cout << "[CHECK-GLOBAL]"
            << " activeNodes=" << g_activeSatmacs.size ()
            << " validPerceptionSlots=" << validPerceptionSlots
            << " resourceCoveredNodes=" << perceptionResourceCoveredNodes
            << " releasedPerceptionResources=" << releasedPerceptionResources
            << " duplicatePerceptionSlots=" << duplicatePerceptionSlots
            << " localCommPercConflicts=" << localCommPercConflicts
            << " result=" << (pass ? "PASS" : "WARN")
            << std::endl;
}

} // namespace

int
main (int argc, char* argv[])
{
  TdmaSatmac::ResetDebugCounters ();
  MacLayerController::ResetDebugCounters ();

  double simTime = 2.0;
  uint32_t activeNodeCount = 2;
  double nodeSpacingMeters = 50.0;
  uint32_t slotTimeUs = 1000;
  uint32_t frameLen = 64;
  double periodicStartMs = 1000.0;
  double aperiodicStartMs = 1050.0;
  double aperiodicBaseIntervalMs = 50.0;
  double aperiodicExponentialMeanMs = 50.0;
  bool variableAperiodicPacketSize = true;
  double perceptionFirstRequestMs = 1100.0;
  double perceptionRequestSpacingMs = 60.0;
  double perceptionRequestIntervalMs = 100.0;
  bool enableCarlaPerception = false;
  std::string grpcHost = "localhost";
  uint32_t grpcPort = 1337;
  uint32_t carlaTickMs = 50;
  g_periodic.label = "PERIODIC";
  g_periodic.packetSize = 200;
  g_periodic.packetCount = 10;
  g_periodic.packetInterval = MilliSeconds (100);
  g_periodic.aperiodic = false;
  g_aperiodic.label = "APERIODIC";
  g_aperiodic.packetSize = 200;
  g_aperiodic.packetCount = 1000;
  g_aperiodic.packetInterval = MilliSeconds (100);
  g_aperiodic.aperiodic = true;
  g_aperiodic.variablePacketSize = variableAperiodicPacketSize;
  g_aperiodic.randomInterval = true;
  g_aperiodic.aperiodicBaseInterval = MilliSeconds (aperiodicBaseIntervalMs);
  g_aperiodic.aperiodicExponentialMean = MilliSeconds (aperiodicExponentialMeanMs);
  g_aperiodic.packetSizeRv = CreateObject<UniformRandomVariable> ();
  g_aperiodic.intervalRv = CreateObject<ExponentialRandomVariable> ();

  CommandLine cmd;
  cmd.AddValue ("simTime", "Simulation time in seconds", simTime);
  cmd.AddValue ("activeNodeCount",
                "Number of active demo nodes. Node 0 is still created as an unused SATMAC placeholder.",
                activeNodeCount);
  cmd.AddValue ("nodeSpacingMeters",
                "Distance between adjacent demo nodes on the x axis",
                nodeSpacingMeters);
  cmd.AddValue ("expectedNeighborRangeMeters",
                "Range used by demo checks to decide which directed links should receive broadcast packets",
                g_expectedNeighborRangeMeters);
  cmd.AddValue ("slotTimeUs", "TDMA slot duration in microseconds", slotTimeUs);
  cmd.AddValue ("frameLen", "SATMAC frame length in slots", frameLen);
  cmd.AddValue ("periodicPacketCount",
                "Periodic UDP broadcast packets sent by each active demo node",
                g_periodic.packetCount);
  cmd.AddValue ("aperiodicPacketCountLimit",
                "Maximum aperiodic packets generated by each active demo node",
                g_aperiodic.packetCount);
  cmd.AddValue ("periodicStartMs",
                "Periodic TDMA broadcast traffic start time in milliseconds",
                periodicStartMs);
  cmd.AddValue ("aperiodicStartMs",
                "First aperiodic traffic start time in milliseconds",
                aperiodicStartMs);
  cmd.AddValue ("aperiodicBaseIntervalMs",
                "Fixed component of aperiodic inter-packet interval",
                aperiodicBaseIntervalMs);
  cmd.AddValue ("aperiodicExponentialMeanMs",
                "Mean of exponential component of aperiodic inter-packet interval",
                aperiodicExponentialMeanMs);
  cmd.AddValue ("variableAperiodicPacketSize",
                "Use 200..1200B random aperiodic packet sizes",
                variableAperiodicPacketSize);
  cmd.AddValue ("printMissingPackets",
                "Print per-packet missing sequence details in communication summaries",
                g_printMissingPackets);
  cmd.AddValue ("perceptionFirstRequestMs",
                "Perception request time for the first active demo node",
                perceptionFirstRequestMs);
  cmd.AddValue ("perceptionRequestSpacingMs",
                "Spacing between perception request times of adjacent active demo nodes",
                perceptionRequestSpacingMs);
  cmd.AddValue ("perceptionDemandMode",
                "Perception demand generation mode: periodic or fixed-count",
                g_perceptionDemandMode);
  cmd.AddValue ("perceptionRequestsPerNode",
                "Number of perception requests generated by each active demo node in fixed-count mode",
                g_perceptionRequestsPerNode);
  cmd.AddValue ("perceptionRequestIntervalMs",
                "Interval between repeated perception requests of the same demo node",
                perceptionRequestIntervalMs);
  cmd.AddValue ("enableCarlaPerception",
                "Read CARLA radar data through gRPC when a SATMAC perception slot executes",
                enableCarlaPerception);
  cmd.AddValue ("grpcHost", "CARLA gRPC host", grpcHost);
  cmd.AddValue ("grpcPort", "CARLA gRPC port", grpcPort);
  cmd.AddValue ("carlaTickMs", "CARLA world tick interval in milliseconds", carlaTickMs);
  cmd.Parse (argc, argv);
  NS_ABORT_MSG_IF (activeNodeCount < 2,
                   "satmac_perception_minimal_demo needs at least 2 active demo nodes");
  NS_ABORT_MSG_IF (activeNodeCount > 250,
                   "activeNodeCount must be <= 250 because DemoPacketTag stores sender id in one byte");
  NS_ABORT_MSG_IF (frameLen == 0, "frameLen must be greater than 0");
  NS_ABORT_MSG_IF (g_perceptionDemandMode != "periodic" &&
                   g_perceptionDemandMode != "fixed-count",
                   "perceptionDemandMode must be either periodic or fixed-count");
  NS_ABORT_MSG_IF (g_perceptionDemandMode == "fixed-count" &&
                   g_perceptionRequestsPerNode == 0,
                   "perceptionRequestsPerNode must be greater than 0 in fixed-count mode");
  NS_ABORT_MSG_IF (perceptionRequestIntervalMs <= 0.0,
                   "perceptionRequestIntervalMs must be greater than 0");
  g_aperiodic.variablePacketSize = variableAperiodicPacketSize;
  g_aperiodic.aperiodicBaseInterval = MilliSeconds (aperiodicBaseIntervalMs);
  g_aperiodic.aperiodicExponentialMean = MilliSeconds (aperiodicExponentialMeanMs);
  g_periodic.stopTime = Seconds (simTime);
  g_aperiodic.stopTime = Seconds (simTime);

  std::cout << "[SCENARIO]"
            << " activeDemoNodes=" << FormatActiveNodeList (activeNodeCount)
            << " activeNodeCount=" << activeNodeCount
            << " adjacentDistanceM=" << nodeSpacingMeters
            << " expectedNeighborRangeM=" << g_expectedNeighborRangeMeters
            << " activeSpanM=" << (activeNodeCount - 1) * nodeSpacingMeters
            << " simTimeS=" << simTime
            << " frameLen=" << frameLen
            << " slotTimeUs=" << slotTimeUs
            << " phyRate=OfdmRate12MbpsBW10MHz"
            << std::endl;
  std::cout << "[TRAFFIC] type=periodic"
            << " access=TDMA"
            << " packetSizeB=" << g_periodic.packetSize
            << " countPerNode=" << g_periodic.packetCount
            << " intervalMs=" << g_periodic.packetInterval.GetMilliSeconds ()
            << " firstNodeStartMs=" << periodicStartMs
            << " nodeStartSpacingMs=10"
            << std::endl;
  std::cout << "[TRAFFIC] type=aperiodic"
            << " access=slot-group-CSMA"
            << " packetSizeB=" << (variableAperiodicPacketSize ? "200-1200" : "200")
            << " interval=" << aperiodicBaseIntervalMs
            << "ms+Exp(mean=" << aperiodicExponentialMeanMs << "ms)"
            << " firstNodeStartMs=" << aperiodicStartMs
            << " nodeStartSpacingMs=30"
            << std::endl;
  std::cout << "[PERCEPTION-CONFIG]"
            << " mode=DEDICATED"
            << " demandMode=" << g_perceptionDemandMode
            << " requestsPerActiveNode="
            << (g_perceptionDemandMode == "periodic" ?
                  std::string ("auto") :
                  std::to_string (g_perceptionRequestsPerNode))
            << " firstRequestMs=" << perceptionFirstRequestMs
            << " requestSpacingMs=" << perceptionRequestSpacingMs
            << " perNodeIntervalMs=" << perceptionRequestIntervalMs
            << " resource=dedicated-slot"
            << std::endl;

  NodeContainer nodes;
  nodes.Create (activeNodeCount + 1);

  MobilityHelper mobility;
  Ptr<ListPositionAllocator> positionAlloc = CreateObject<ListPositionAllocator> ();
  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      positionAlloc->Add (Vector (i * nodeSpacingMeters, 0.0, 100.0));
    }
  mobility.SetPositionAllocator (positionAlloc);
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility.Install (nodes);

  YansWifiChannelHelper tdmaChannelHelper = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper tdmaPhy;
  tdmaPhy.SetChannel (tdmaChannelHelper.Create ());
  tdmaPhy.Set ("TxPowerStart", DoubleValue (23.0));
  tdmaPhy.Set ("TxPowerEnd", DoubleValue (23.0));

  NqosWaveMacHelper tdmaMacHelper = NqosWaveMacHelper::Default ();
  Wifi80211pHelper tdmaWifi = Wifi80211pHelper::Default ();
  tdmaWifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                    "DataMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                    "ControlMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                    "NonUnicastMode", StringValue ("OfdmRate12MbpsBW10MHz"));

  NetDeviceContainer tdmaDevices = tdmaWifi.Install (tdmaPhy, tdmaMacHelper, nodes, 1);

  YansWifiChannelHelper csmaChannelHelper = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper csmaPhy;
  csmaPhy.SetChannel (csmaChannelHelper.Create ());
  csmaPhy.Set ("TxPowerStart", DoubleValue (23.0));
  csmaPhy.Set ("TxPowerEnd", DoubleValue (23.0));

  NqosWaveMacHelper csmaMacHelper = NqosWaveMacHelper::Default ();
  Wifi80211pHelper csmaWifi = Wifi80211pHelper::Default ();
  csmaWifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                    "DataMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                    "ControlMode", StringValue ("OfdmRate12MbpsBW10MHz"),
                                    "NonUnicastMode", StringValue ("OfdmRate12MbpsBW10MHz"));

  NetDeviceContainer csmaDevices = csmaWifi.Install (csmaPhy, csmaMacHelper, nodes);
  InitializeCommCounters (g_periodic.counters, nodes.GetN ());
  InitializeCommCounters (g_aperiodic.counters, nodes.GetN ());

  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      Ptr<WifiNetDevice> tdmaDevice = DynamicCast<WifiNetDevice> (tdmaDevices.Get (i));
      Ptr<WifiNetDevice> csmaDevice = DynamicCast<WifiNetDevice> (csmaDevices.Get (i));
      Ptr<MacLayerController> controller = CreateObject<MacLayerController> ();
      controller->Initialize (tdmaDevice, csmaDevice, nodes.Get (i));
      nodes.Get (i)->AggregateObject (controller);

      tdmaDevice->GetPhy ()->TraceConnectWithoutContext (
        "PhyTxBegin", MakeBoundCallback (&PhyTxBeginTrace, true, i));
      tdmaDevice->GetPhy ()->TraceConnectWithoutContext (
        "PhyRxDrop", MakeBoundCallback (&PhyRxDropTrace, true, i));
      csmaDevice->GetPhy ()->TraceConnectWithoutContext (
        "PhyTxBegin", MakeBoundCallback (&PhyTxBeginTrace, false, i));
      csmaDevice->GetPhy ()->TraceConnectWithoutContext (
        "PhyRxDrop", MakeBoundCallback (&PhyRxDropTrace, false, i));
    }

  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      Ptr<WifiNetDevice> wifiDev = DynamicCast<WifiNetDevice> (tdmaDevices.Get (i));
      Ptr<OcbWifiMac> ocbMac = wifiDev ? DynamicCast<OcbWifiMac> (wifiDev->GetMac ()) : nullptr;
      Ptr<TdmaSatmac> satmac =
        ocbMac ? DynamicCast<TdmaSatmac> (ocbMac->GetTdmaObject ()) : nullptr;
      if (!satmac)
        {
          if (g_printValidationDetails)
            {
              std::cout << "[NODE] demoNode=" << i << " satmacReady=0" << std::endl;
            }
          continue;
        }

      satmac->SetGlobalSti (static_cast<int> (i) + 1);
      satmac->SetSlotTime (MicroSeconds (slotTimeUs));
      satmac->SetFrameLen (static_cast<int> (frameLen));
      satmac->SetPerceptionReadCallback (MakeCallback (&OnPerceptionRead));
      satmac->setNodePtr (nodes.Get (i));
      satmac->SetSlotGroupConfig (true, false, 0.4, 0.8);

      if (i > 0)
        {
          if (g_printValidationDetails)
            {
              Vector position = nodes.Get (i)->GetObject<MobilityModel> ()->GetPosition ();
              std::cout << "[NODE] demoNode=" << i
                        << " ns3NodeId=" << nodes.Get (i)->GetId ()
                        << " sti=" << satmac->GetGlobalSti ()
                        << " position=(" << position.x << "," << position.y << "," << position.z << ")"
                        << std::endl;
            }
        }
    }

  InternetStackHelper internet;
  internet.Install (nodes);

  Ipv4AddressHelper ipv4;
  ipv4.SetBase ("10.1.0.0", "255.255.255.0");
  g_periodic.interfaces = ipv4.Assign (tdmaDevices);

  Ipv4AddressHelper csmaIpv4;
  csmaIpv4.SetBase ("10.2.0.0", "255.255.255.0");
  g_aperiodic.alternateInterfaces = csmaIpv4.Assign (csmaDevices);
  // Aperiodic packets are first injected through the TDMA/SATMAC side and
  // then moved to the CSMA side by MacLayerController during a slot-group
  // window.  Their IP source address is therefore still the TDMA address.
  // If a packet is generated while the node is already in a slot-group
  // window, it is sent directly through CSMA and uses the CSMA address.
  g_aperiodic.interfaces = g_periodic.interfaces;

  const uint16_t periodicPort = 5000;
  const uint16_t aperiodicPort = 5001;
  TypeId udpFactory = TypeId::LookupByName ("ns3::UdpSocketFactory");
  g_periodic.txSockets.resize (nodes.GetN ());
  g_periodic.rxSockets.resize (nodes.GetN ());
  g_aperiodic.txSockets.resize (nodes.GetN ());
  g_aperiodic.csmaTxSockets.resize (nodes.GetN ());
  g_aperiodic.rxSockets.resize (nodes.GetN ());
  for (uint32_t i = 0; i < nodes.GetN (); ++i)
    {
      Ptr<Socket> periodicSocket = Socket::CreateSocket (nodes.Get (i), udpFactory);
      periodicSocket->BindToNetDevice (tdmaDevices.Get (i));
      NS_ABORT_MSG_IF (
        periodicSocket->Bind (InetSocketAddress (Ipv4Address::GetAny (), periodicPort)) < 0,
        "Failed to bind periodic UDP socket for demo node " << i);
      periodicSocket->SetAllowBroadcast (true);
      NS_ABORT_MSG_IF (
        periodicSocket->Connect (
          InetSocketAddress (Ipv4Address ("255.255.255.255"), periodicPort)) < 0,
        "Failed to connect periodic broadcast socket for demo node " << i);
      periodicSocket->SetRecvCallback (
        MakeBoundCallback (&ReceiveDemoPacket, &g_periodic, i));
      g_periodic.txSockets[i] = periodicSocket;
      g_periodic.rxSockets[i] = periodicSocket;

      Ptr<Socket> aperiodicTxSocket = Socket::CreateSocket (nodes.Get (i), udpFactory);
      aperiodicTxSocket->BindToNetDevice (tdmaDevices.Get (i));
      NS_ABORT_MSG_IF (aperiodicTxSocket->Bind () < 0,
                       "Failed to bind aperiodic TX socket for demo node " << i);
      aperiodicTxSocket->SetAllowBroadcast (true);
      NS_ABORT_MSG_IF (
        aperiodicTxSocket->Connect (
          InetSocketAddress (Ipv4Address ("255.255.255.255"), aperiodicPort)) < 0,
        "Failed to connect aperiodic broadcast TX socket for demo node " << i);
      g_aperiodic.txSockets[i] = aperiodicTxSocket;

      Ptr<Socket> aperiodicCsmaTxSocket = Socket::CreateSocket (nodes.Get (i), udpFactory);
      aperiodicCsmaTxSocket->BindToNetDevice (csmaDevices.Get (i));
      NS_ABORT_MSG_IF (aperiodicCsmaTxSocket->Bind () < 0,
                       "Failed to bind aperiodic CSMA TX socket for demo node " << i);
      aperiodicCsmaTxSocket->SetAllowBroadcast (true);
      NS_ABORT_MSG_IF (
        aperiodicCsmaTxSocket->Connect (
          InetSocketAddress (Ipv4Address ("255.255.255.255"), aperiodicPort)) < 0,
        "Failed to connect aperiodic broadcast CSMA TX socket for demo node " << i);
      g_aperiodic.csmaTxSockets[i] = aperiodicCsmaTxSocket;

      Ptr<Socket> aperiodicRxSocket = Socket::CreateSocket (nodes.Get (i), udpFactory);
      NS_ABORT_MSG_IF (
        aperiodicRxSocket->Bind (InetSocketAddress (Ipv4Address::GetAny (), aperiodicPort)) < 0,
        "Failed to bind aperiodic RX socket for demo node " << i);
      aperiodicRxSocket->SetRecvCallback (
        MakeBoundCallback (&ReceiveDemoPacket, &g_aperiodic, i));
      g_aperiodic.rxSockets[i] = aperiodicRxSocket;
    }

  // Keep node 0 unused because the current H-SATMAC slot handler returns early for ns-3 node id 0.
  g_activeDemoNodes.clear ();
  g_activeSatmacs.clear ();
  std::vector<CarlaBindingInfo> carlaBindings;
  for (uint32_t demoNode = 1; demoNode <= activeNodeCount; ++demoNode)
    {
      Ptr<TdmaSatmac> satmac = GetSatmac (nodes.Get (demoNode));
      g_activeDemoNodes.push_back (demoNode);
      g_activeSatmacs.push_back (satmac);
      if (satmac)
        {
          CarlaBindingInfo binding;
          binding.demoNode = demoNode;
          binding.sti = satmac->GetGlobalSti ();
          binding.ns3Position = nodes.Get (demoNode)->GetObject<MobilityModel> ()->GetPosition ();
          carlaBindings.push_back (binding);
        }
    }

  g_carlaClient = std::make_unique<SatmacCarlaPerceptionClient> (
    enableCarlaPerception,
    grpcHost,
    grpcPort,
    carlaTickMs);
  if (!g_carlaClient->Initialize (carlaBindings))
    {
      return 1;
    }
  g_carlaClient->StartWorldTick ();

  g_expectedPerceptionRequests = 0;
  const double finalSummaryTimeMs = std::max (0.0, simTime * 1000.0 - 5.0);
  for (std::size_t i = 0; i < g_activeDemoNodes.size (); ++i)
    {
      uint32_t demoNode = g_activeDemoNodes[i];
      Ptr<TdmaSatmac> satmac = g_activeSatmacs[i];
      const double firstPerceptionRequestMs =
        perceptionFirstRequestMs + i * perceptionRequestSpacingMs;

      Simulator::Schedule (MilliSeconds (periodicStartMs + i * 10.0),
                           &SendDemoPacket,
                           &g_periodic,
                           demoNode,
                           0);
      Simulator::Schedule (MilliSeconds (aperiodicStartMs + i * 30.0),
                           &SendDemoPacket,
                           &g_aperiodic,
                           demoNode,
                           0);

      if (g_perceptionDemandMode == "fixed-count")
        {
          for (uint32_t requestIndex = 0;
               requestIndex < g_perceptionRequestsPerNode;
               ++requestIndex)
            {
              const double requestTimeMs =
                firstPerceptionRequestMs + requestIndex * perceptionRequestIntervalMs;
              if (requestTimeMs > finalSummaryTimeMs)
                {
                  break;
                }

              Simulator::Schedule (MilliSeconds (requestTimeMs),
                                   &TriggerPerception,
                                   satmac,
                                   static_cast<int> (demoNode));
              ++g_expectedPerceptionRequests;
            }
        }
      else
        {
          for (double requestTimeMs = firstPerceptionRequestMs;
               requestTimeMs <= finalSummaryTimeMs + 1e-9;
               requestTimeMs += perceptionRequestIntervalMs)
            {
              Simulator::Schedule (MilliSeconds (requestTimeMs),
                                   &TriggerPerception,
                                   satmac,
                                   static_cast<int> (demoNode));
              ++g_expectedPerceptionRequests;
            }
        }

      if (g_printValidationDetails)
        {
          Simulator::Schedule (Seconds (simTime) - MilliSeconds (5),
                               &PrintPerceptionStats,
                               satmac,
                               static_cast<int> (demoNode));
          Simulator::Schedule (Seconds (simTime) - MilliSeconds (5),
                               &PrintFiPerceptionSummary,
                               satmac,
                               static_cast<int> (demoNode));
        }
    }
  if (g_printValidationDetails)
    {
      std::cout << "[PERCEPTION-SCHEDULE]"
                << " demandMode=" << g_perceptionDemandMode
                << " expectedRequests=" << g_expectedPerceptionRequests
                << " scheduleUntilMs=" << finalSummaryTimeMs
                << std::endl;
    }

  Simulator::Schedule (Seconds (simTime) - MilliSeconds (5),
                       &PrintCommunicationSummary,
                       &g_periodic);
  Simulator::Schedule (Seconds (simTime) - MilliSeconds (5),
                       &PrintCommunicationSummary,
                       &g_aperiodic);
  Simulator::Schedule (Seconds (simTime) - MilliSeconds (5), &PrintSlotGroupSummary);
  Simulator::Schedule (Seconds (simTime) - MilliSeconds (5), &PrintCarlaSummary);
  Simulator::Schedule (Seconds (simTime) - MilliSeconds (5), &PrintPerceptionDemandSummary);
  if (g_printValidationDetails)
    {
      Simulator::Schedule (Seconds (simTime) - MilliSeconds (5), &PrintGlobalResourceCheck);
      for (std::size_t i = 0; i < g_activeDemoNodes.size (); ++i)
        {
          Simulator::Schedule (Seconds (simTime) - MilliSeconds (5),
                               &PrintFinalCheck,
                               g_activeSatmacs[i],
                               static_cast<int> (g_activeDemoNodes[i]));
        }
    }

  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();
  if (g_carlaClient)
    {
      g_carlaClient->Finish ();
    }
  Simulator::Destroy ();
  return 0;
}
