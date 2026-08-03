/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "ns3/core-module.h"
#include "ns3/carla.grpc.pb.h"
#include "google/protobuf/empty.pb.h"
#include "grpcpp/grpcpp.h"

#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("RadarClientDemo");

enum class SlotUsageType
{
  Communication,
  Sensing
};

struct SlotReservation
{
  SlotUsageType usageType;
  int vehicleId;
  Time startTime;
  Time duration;
  bool executed;
};

struct PerceptionNodeState
{
  int vehicleId;
  bool hasPendingDemand;
  bool hasReservedSlot;
  Time reservedSlotTime;
  Time reservedSlotEndTime;
  uint64_t lastRadarTimestampMs;
  Time lastLocalUpdate;
  uint32_t demandPeriodMs;
  uint32_t demandCount;
  uint32_t reserveCount;
  uint32_t executeCount;
  carla::RadarData cachedRadarData;
};

class RadarPerceptionStage2Demo
{
public:
  RadarPerceptionStage2Demo(const std::string& grpcHost, uint32_t grpcPort)
  {
    std::string target = grpcHost + ":" + std::to_string(grpcPort);
    auto channel = grpc::CreateChannel(target, grpc::InsecureChannelCredentials());
    m_stub = carla::CarlaAdapter::NewStub(channel);
  }

  bool Initialize()
  {
    if (!AdvanceWorld())
      {
        return false;
      }

    google::protobuf::Empty empty;
    grpc::ClientContext actorsContext;
    carla::ActorIds actors;
    grpc::Status actorsStatus = m_stub->GetManagedActorsIds(&actorsContext, empty, &actors);
    if (!actorsStatus.ok())
      {
        std::cerr << "GetManagedActorsIds failed: " << actorsStatus.error_message() << std::endl;
        return false;
      }

    if (actors.actorid_size() == 0)
      {
        std::cerr << "No managed vehicles available" << std::endl;
        return false;
      }

    std::cout << "Managed vehicle ids:";
    for (int i = 0; i < actors.actorid_size(); ++i)
      {
        std::cout << " " << actors.actorid(i);
        m_nodes.push_back({actors.actorid(i),
                           false,
                           false,
                           Seconds(0),
                           Seconds(0),
                           0,
                           Seconds(0),
                           50,
                           0,
                           0,
                           0,
                           carla::RadarData()});
      }
    std::cout << std::endl;

    ScheduleInitialDemands();
    return true;
  }

  void Start()
  {
    Simulator::Schedule(MilliSeconds(50), &RadarPerceptionStage2Demo::TickWorld, this);
  }

private:
  bool AdvanceWorld()
  {
    google::protobuf::Empty empty;
    grpc::ClientContext stepContext;
    carla::Boolean stepResult;
    grpc::Status stepStatus = m_stub->ExecuteOneTimeStep(&stepContext, empty, &stepResult);
    if (!stepStatus.ok())
      {
        std::cerr << "ExecuteOneTimeStep failed: " << stepStatus.error_message() << std::endl;
        return false;
      }
    return stepResult.value();
  }

  void TickWorld()
  {
    if (!AdvanceWorld())
      {
        Simulator::Stop();
        return;
      }
    Simulator::Schedule(MilliSeconds(50), &RadarPerceptionStage2Demo::TickWorld, this);
  }

  void ScheduleInitialDemands()
  {
    std::mt19937 rng(12345);
    std::uniform_int_distribution<uint32_t> phaseDistribution(0, 49);

    for (auto& node : m_nodes)
      {
        uint32_t initialOffsetMs = phaseDistribution(rng);
        std::cout << "[INIT] node=" << node.vehicleId
                  << " firstDemandAt=" << initialOffsetMs
                  << " ms period=" << node.demandPeriodMs << " ms" << std::endl;
        Simulator::Schedule(MilliSeconds(initialOffsetMs),
                            &RadarPerceptionStage2Demo::GeneratePerceptionDemandForNode,
                            this,
                            node.vehicleId);
      }
  }

  void GeneratePerceptionDemandForNode(int vehicleId)
  {
    auto* node = FindNode(vehicleId);
    if (node == nullptr)
      {
        return;
      }

    node->hasPendingDemand = true;
    node->demandCount++;

    std::cout << "[DEMAND] t=" << Simulator::Now().GetMilliSeconds()
              << " ms node=" << node->vehicleId
              << " pending=1 reserved=" << (node->hasReservedSlot ? 1 : 0) << std::endl;

    ReservePerceptionSlotForNode(vehicleId);

    Simulator::Schedule(MilliSeconds(node->demandPeriodMs),
                        &RadarPerceptionStage2Demo::GeneratePerceptionDemandForNode,
                        this,
                        node->vehicleId);
  }

  void ReservePerceptionSlotForNode(int vehicleId)
  {
    auto* node = FindNode(vehicleId);
    if (node == nullptr || !node->hasPendingDemand || node->hasReservedSlot)
      {
        return;
      }

    Time earliestStart = Simulator::Now() + MilliSeconds(1);
    Time reservationStart = FindNextFreeSlot(earliestStart, MilliSeconds(1));
    Time reservationEnd = reservationStart + MilliSeconds(1);

    node->hasReservedSlot = true;
    node->reservedSlotTime = reservationStart;
    node->reservedSlotEndTime = reservationEnd;
    node->reserveCount++;

    m_slotTable[reservationStart.GetMilliSeconds()] =
        {SlotUsageType::Sensing, vehicleId, reservationStart, MilliSeconds(1), false};

    std::cout << "[RESERVE] t=" << Simulator::Now().GetMilliSeconds()
              << " ms node=" << node->vehicleId
              << " execAt=" << reservationStart.GetMilliSeconds()
              << " ms type=SENS" << std::endl;

    Simulator::Schedule(reservationStart - Simulator::Now(),
                        &RadarPerceptionStage2Demo::ExecuteReservation,
                        this,
                        vehicleId,
                        reservationStart.GetMilliSeconds());
  }

  Time FindNextFreeSlot(Time earliestStart, Time duration)
  {
    Time candidate = earliestStart;
    while (true)
      {
        bool conflict = false;
        Time candidateEnd = candidate + duration;

        for (const auto& item : m_slotTable)
          {
            const SlotReservation& reservation = item.second;
            Time reservationEnd = reservation.startTime + reservation.duration;
            if (!(candidateEnd <= reservation.startTime || candidate >= reservationEnd))
              {
                conflict = true;
                break;
              }
          }

        if (!conflict)
          {
            return candidate;
          }

        candidate += MilliSeconds(1);
      }
  }

  void ExecuteReservation(int vehicleId, uint64_t reservationStartMs)
  {
    auto* node = FindNode(vehicleId);
    if (node == nullptr || !node->hasReservedSlot || node->reservedSlotTime.GetMilliSeconds() != reservationStartMs)
      {
        return;
      }

    auto it = m_slotTable.find(reservationStartMs);
    if (it == m_slotTable.end() || it->second.executed)
      {
        return;
      }

    it->second.executed = true;

    std::cout << "[EXECUTE] t=" << Simulator::Now().GetMilliSeconds()
              << " ms node=" << node->vehicleId
              << " reservedAt=" << reservationStartMs << " ms type=SENS" << std::endl;

    carla::RadarData latest = ReadRadarData(node->vehicleId);
    node->cachedRadarData = latest;
    node->lastRadarTimestampMs = latest.timestamp();
    node->lastLocalUpdate = Simulator::Now();
    node->hasPendingDemand = false;
    node->hasReservedSlot = false;
    node->reservedSlotTime = Seconds(0);
    node->reservedSlotEndTime = Seconds(0);
    node->executeCount++;

    std::cout << "[UPDATE] t=" << Simulator::Now().GetMilliSeconds()
              << " ms node=" << node->vehicleId
              << " carlaTs=" << node->lastRadarTimestampMs
              << " ms detections=" << latest.detections_size()
              << " demandCount=" << node->demandCount
              << " reserveCount=" << node->reserveCount
              << " executeCount=" << node->executeCount << std::endl;

    if (Simulator::Now().GetMilliSeconds() % 100 == 0)
      {
        PrintSlotTableSummary();
      }
  }

  carla::RadarData ReadRadarData(int vehicleId)
  {
    grpc::ClientContext radarContext;
    carla::Number request;
    request.set_num(vehicleId);
    carla::RadarData radarData;
    grpc::Status radarStatus = m_stub->GetRadarData(&radarContext, request, &radarData);
    if (!radarStatus.ok())
      {
        std::cerr << "GetRadarData failed for vehicle " << vehicleId
                  << ": " << radarStatus.error_message() << std::endl;
        return carla::RadarData();
      }
    return radarData;
  }

  void PrintSlotTableSummary()
  {
    std::cout << "--- Slot Table ---" << std::endl;
    for (const auto& item : m_slotTable)
      {
        const SlotReservation& r = item.second;
        std::cout << "slot=" << r.startTime.GetMilliSeconds()
                  << "ms owner=" << r.vehicleId
                  << " type=" << (r.usageType == SlotUsageType::Sensing ? "SENS" : "COMM")
                  << " executed=" << (r.executed ? 1 : 0) << std::endl;
      }
  }

  PerceptionNodeState*
  FindNode(int vehicleId)
  {
    for (auto& node : m_nodes)
      {
        if (node.vehicleId == vehicleId)
          {
            return &node;
          }
      }
    return nullptr;
  }

private:
  std::unique_ptr<carla::CarlaAdapter::Stub> m_stub;
  std::vector<PerceptionNodeState> m_nodes;
  std::map<uint64_t, SlotReservation> m_slotTable;
};

int
main(int argc, char* argv[])
{
  std::string grpcHost = "localhost";
  uint32_t grpcPort = 1337;
  double simTimeSeconds = 0.3;

  CommandLine cmd;
  cmd.AddValue("grpcHost", "gRPC host", grpcHost);
  cmd.AddValue("grpcPort", "gRPC port", grpcPort);
  cmd.AddValue("simTime", "Simulation time in seconds", simTimeSeconds);
  cmd.Parse(argc, argv);

  RadarPerceptionStage2Demo demo(grpcHost, grpcPort);
  if (!demo.Initialize())
    {
      return 1;
    }

  demo.Start();
  Simulator::Stop(Seconds(simTimeSeconds));
  Simulator::Run();
  Simulator::Destroy();
  return 0;
}
