/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2014 North Carolina State University
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: Scott E. Carpenter <scarpen@ncsu.edu>
 *
 */

#include "ns3/bsm-application.h"
#include "ns3/log.h"
#include "ns3/wave-net-device.h"
#include "ns3/wave-mac-helper.h"
#include "ns3/wave-helper.h"
#include "ns3/mobility-model.h"
#include "ns3/mobility-helper.h"
#include "ns3/boolean.h"
#include "ns3/uinteger.h"
#include "ns3/AperiodicTag.h"
#include "ns3/MacLayerController.h"
#include "ns3/bsm-timetag.h"
#include "ns3/ocb-wifi-mac.h"
#include "ns3/run_number.h"
#include "ns3/tdma-satmac.h"
#include "ns3/wifi-net-device.h"

NS_LOG_COMPONENT_DEFINE ("BsmApplication");

namespace ns3 {

// (Arbitrary) port for establishing socket to transmit WAVE BSMs
int BsmApplication::wavePort = 9080;

namespace
{
std::vector<uint64_t> g_periodicNodeTx;
std::vector<uint64_t> g_periodicNodeRx;
std::vector<uint64_t> g_aperiodicNodeTx;
std::vector<uint64_t> g_aperiodicNodeRx;
uint64_t g_aperiodicAttemptOnTdma = 0;
uint64_t g_aperiodicAttemptOnCsma = 0;
uint64_t g_aperiodicSendFailOnTdma = 0;
uint64_t g_aperiodicSendFailOnCsma = 0;

void
EnsureCounterSize (uint32_t nodeId)
{
  std::size_t size = static_cast<std::size_t> (nodeId) + 1;
  g_periodicNodeTx.resize (std::max (g_periodicNodeTx.size (), size), 0);
  g_periodicNodeRx.resize (std::max (g_periodicNodeRx.size (), size), 0);
  g_aperiodicNodeTx.resize (std::max (g_aperiodicNodeTx.size (), size), 0);
  g_aperiodicNodeRx.resize (std::max (g_aperiodicNodeRx.size (), size), 0);
}

uint64_t
CounterAt (const std::vector<uint64_t>& counters, uint32_t nodeId)
{
  return nodeId < counters.size () ? counters[nodeId] : 0;
}
} // namespace

NS_OBJECT_ENSURE_REGISTERED (BsmApplication);

TypeId
BsmApplication::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::BsmApplication")
    .SetParent<Application> ()
    .SetGroupName ("Wave")
    .AddConstructor<BsmApplication> ()
    .AddAttribute ("EnableAperiodicTraffic",
                   "Generate tagged aperiodic broadcast traffic in addition to periodic BSMs.",
                   BooleanValue (true),
                   MakeBooleanAccessor (&BsmApplication::m_enableAperiodicTraffic),
                   MakeBooleanChecker ())
    .AddAttribute ("AperiodicBaseInterval",
                   "Fixed component of the aperiodic inter-packet interval.",
                   TimeValue (MilliSeconds (50)),
                   MakeTimeAccessor (&BsmApplication::m_aperiodicBaseInterval),
                   MakeTimeChecker ())
    .AddAttribute ("AperiodicExponentialMean",
                   "Mean of the exponential component of the aperiodic inter-packet interval.",
                   TimeValue (MilliSeconds (50)),
                   MakeTimeAccessor (&BsmApplication::m_aperiodicExponentialMean),
                   MakeTimeChecker ())
    .AddAttribute ("EnablePerceptionDemand",
                   "Generate periodic sensing requests for the node's SATMAC instance.",
                   BooleanValue (false),
                   MakeBooleanAccessor (&BsmApplication::m_enablePerceptionDemand),
                   MakeBooleanChecker ())
    .AddAttribute ("PerceptionRequiredSlots",
                   "Contiguous slots per sensing task: 1, 5 or 10.",
                   UintegerValue (1),
                   MakeUintegerAccessor (&BsmApplication::m_perceptionRequiredSlots),
                   MakeUintegerChecker<uint32_t> (1, 10))
    .AddAttribute ("PerceptionInterval",
                   "Interval between sensing requests.",
                   TimeValue (MilliSeconds (100)),
                   MakeTimeAccessor (&BsmApplication::m_perceptionInterval),
                   MakeTimeChecker ())
    .AddAttribute ("PerceptionFirstDelay",
                   "Delay before the first sensing request.",
                   TimeValue (MilliSeconds (50)),
                   MakeTimeAccessor (&BsmApplication::m_perceptionFirstDelay),
                   MakeTimeChecker ())
    ;
  return tid;
}

BsmApplication::BsmApplication ()
  : m_waveBsmStats (0),
    m_aperiodicStats (0),
    m_txSafetyRangesSq (),
    m_TotalSimTime (Seconds (10)),
    m_wavePacketSize (200),
    m_numWavePackets (1),
    m_waveInterval (MilliSeconds (100)),
    m_gpsAccuracyNs (10000),
    m_adhocTxInterfaces (0),
    m_nodesMoving (0),
    m_unirv (0),
    m_aperiodicIntervalRv (0),
    m_aperiodicPacketSizeRv (0),
    m_nodeId (0),
    m_chAccessMode (0),
    m_txMaxDelay (MilliSeconds (10)),
    m_prevTxDelay (MilliSeconds (0)),
    m_macLayerController (0),
    m_tdmaDevice (0),
    m_csmaDevice (0),
    m_tdmaSocket (0),
    m_csmaSocket (0),
    m_enableAperiodicTraffic (true),
    m_variableAperiodicPacketSize (false),
    m_aperiodicBaseInterval (MilliSeconds (50)),
    m_aperiodicExponentialMean (MilliSeconds (50)),
    m_enablePerceptionDemand (false),
    m_perceptionRequiredSlots (1),
    m_perceptionInterval (MilliSeconds (100)),
    m_perceptionFirstDelay (MilliSeconds (50))
{
  NS_LOG_FUNCTION (this);
}

BsmApplication::~BsmApplication ()
{
  NS_LOG_FUNCTION (this);
}

void
BsmApplication::DoDispose (void)
{
  NS_LOG_FUNCTION (this);

  m_tdmaSocket = 0;
  m_csmaSocket = 0;
  m_tdmaDevice = 0;
  m_csmaDevice = 0;
  m_macLayerController = 0;

  // chain up
  Application::DoDispose ();
}

// Application Methods
void BsmApplication::StartApplication () // Called at time specified by Start
{
  NS_LOG_FUNCTION (this);

  // setup generation of WAVE BSM messages
  Time waveInterPacketInterval = m_waveInterval;

  // BSMs are not transmitted for the first second
  Time startTime = Seconds (1.0);
  // total length of time transmitting WAVE packets
  Time totalTxTime = m_TotalSimTime - startTime;
  // total WAVE packets needing to be sent
  m_numWavePackets = (uint32_t) (totalTxTime.GetDouble () / m_waveInterval.GetDouble ());

  TypeId tid = TypeId::LookupByName ("ns3::UdpSocketFactory");

  m_macLayerController = m_node->GetObject<MacLayerController> ();
  NS_ABORT_MSG_IF (m_macLayerController == 0,
                   "BsmApplication requires a MacLayerController on node " << m_nodeId);
  m_tdmaDevice = m_macLayerController->GetTdmaDevice ();
  m_csmaDevice = m_macLayerController->GetCsmaDevice ();
  NS_ABORT_MSG_IF (m_tdmaDevice == 0 || m_csmaDevice == 0,
                   "BsmApplication requires both TDMA and CSMA devices on node " << m_nodeId);

  // As in the LAHMAC reference, each application owns one socket per radio.
  // Both sockets receive on the same UDP port, but are bound to different
  // WifiNetDevices.
  m_tdmaSocket = Socket::CreateSocket (GetNode (m_nodeId), tid);
  m_csmaSocket = Socket::CreateSocket (GetNode (m_nodeId), tid);
  m_tdmaSocket->SetRecvCallback (MakeCallback (&BsmApplication::ReceiveWavePacket, this));
  m_csmaSocket->SetRecvCallback (MakeCallback (&BsmApplication::ReceiveWavePacket, this));
  InetSocketAddress local = InetSocketAddress (Ipv4Address::GetAny (), wavePort);
  m_tdmaSocket->BindToNetDevice (m_tdmaDevice);
  m_csmaSocket->BindToNetDevice (m_csmaDevice);
  NS_ABORT_MSG_IF (m_tdmaSocket->Bind (local) < 0,
                   "Unable to bind TDMA BSM socket on node " << m_nodeId);
  NS_ABORT_MSG_IF (m_csmaSocket->Bind (local) < 0,
                   "Unable to bind CSMA BSM socket on node " << m_nodeId);
  m_tdmaSocket->SetAllowBroadcast (true);
  m_csmaSocket->SetAllowBroadcast (true);

  // dest is broadcast address
  InetSocketAddress remote = InetSocketAddress (Ipv4Address ("255.255.255.255"), wavePort);
  NS_ABORT_MSG_IF (m_tdmaSocket->Connect (remote) < 0,
                   "Unable to connect TDMA BSM socket on node " << m_nodeId);
  NS_ABORT_MSG_IF (m_csmaSocket->Connect (remote) < 0,
                   "Unable to connect CSMA BSM socket on node " << m_nodeId);

  // Transmission start time for each BSM:
  // We assume that the start transmission time
  // for the first packet will be on a ns-3 time
  // "Second" boundary - e.g., 1.0 s.
  // However, the actual transmit time must reflect
  // additional effects of 1) clock drift and
  // 2) transmit delay requirements.
  // 1) Clock drift - clocks are not perfectly
  // synchronized across all nodes.  In a VANET
  // we assume all nodes sync to GPS time, which
  // itself is assumed  accurate to, say, 40-100 ns.
  // Thus, the start transmission time must be adjusted
  // by some value, t_drift.
  // 2) Transmit delay requirements - The US
  // minimum performance requirements for V2V
  // BSM transmission expect a random delay of
  // +/- 5 ms, to avoid simultaneous transmissions
  // by all vehicles congesting the channel.  Thus,
  // we need to adjust the start transmission time by
  // some value, t_tx_delay.
  // Therefore, the actual transmit time should be:
  // t_start = t_time + t_drift + t_tx_delay
  // t_drift is always added to t_time.
  // t_tx_delay is supposed to be +/- 5ms, but if we
  // allow negative numbers the time could drift to a value
  // BEFORE the interval start time (i.e., at 100 ms
  // boundaries, we do not want to drift into the
  // previous interval, such as at 95 ms.  Instead,
  // we always want to be at the 100 ms interval boundary,
  // plus [0..10] ms tx delay.
  // Thus, the average t_tx_delay will be
  // within the desired range of [0..10] ms of
  // (t_time + t_drift)

  // WAVE devices sync to GPS time
  // and all devices would like to begin broadcasting
  // their safety messages immediately at the start of
  // the CCH interval.  However, if all do so, then
  // significant collisions occur.  Thus, we assume there
  // is some GPS sync accuracy on GPS devices,
  // typically 40-100 ns.
  // Get a uniformly random number for GPS sync accuracy, in ns.
  Time tDrift = NanoSeconds (m_unirv->GetInteger (0, m_gpsAccuracyNs));

  // When transmitting at a default rate of 10 Hz,
  // the subsystem shall transmit every 100 ms +/-
  // a random value between 0 and 5 ms. [MPR-BSMTX-TXTIM-002]
  // Source: CAMP Vehicle Safety Communications 4 Consortium
  // On-board Minimum Performance Requirements
  // for V2V Safety Systems Version 1.0, December 17, 2014
  // max transmit delay (default 10ms)
  // get value for transmit delay, as number of ns
  uint32_t d_ns = static_cast<uint32_t> (m_txMaxDelay.GetInteger ());
  // convert random tx delay to ns-3 time
  // see note above regarding centering tx delay
  // offset by 5ms + a random value.
  Time txDelay = NanoSeconds (m_unirv->GetInteger (0, d_ns));
  m_prevTxDelay = txDelay;

  Time txTime = startTime + tDrift + txDelay;
  // schedule transmission of first packet
  Simulator::ScheduleWithContext (m_tdmaSocket->GetNode ()->GetId (),
                                  txTime, &BsmApplication::GenerateWaveTraffic, this,
                                  m_tdmaSocket, m_wavePacketSize, m_numWavePackets, waveInterPacketInterval, m_nodeId);

  if (m_enableAperiodicTraffic)
    {
      NS_ABORT_MSG_IF (!m_aperiodicBaseInterval.IsStrictlyPositive () &&
                         !m_aperiodicExponentialMean.IsStrictlyPositive (),
                       "Aperiodic traffic requires a positive base interval or exponential mean");
      Time firstAperiodicTime = startTime + GetAperiodicRandomInterval ();
      if (firstAperiodicTime < m_TotalSimTime)
        {
          Simulator::ScheduleWithContext (m_node->GetId (),
                                          firstAperiodicTime,
                                          &BsmApplication::GenerateAperiodicTraffic,
                                          this);
        }
    }
//感知需求
  if (m_enablePerceptionDemand)
    {
      // 只在启动时抽取一次[0,30ms)相位；后续保持固定周期，不逐次抖动。
      NS_ASSERT (m_perceptionPhaseRv);
      const Time phase = Seconds (m_perceptionPhaseRv->GetValue (0.0, 0.030));
      const Time firstDelay = m_perceptionFirstDelay + phase;
      if (Simulator::Now () + firstDelay < m_TotalSimTime)
        Simulator::ScheduleWithContext (m_tdmaSocket->GetNode ()->GetId (),
                                        firstDelay,
                                        &BsmApplication::GeneratePerceptionDemand,
                                        this);
    }
}

void BsmApplication::StopApplication () // Called at time specified by Stop
{
  NS_LOG_FUNCTION (this);
  if (m_tdmaSocket)
    {
      m_tdmaSocket->Close ();
    }
  if (m_csmaSocket)
    {
      m_csmaSocket->Close ();
    }
}

void
BsmApplication::Setup (Ipv4InterfaceContainer & i,
                       int nodeId,
                       Time totalTime,
                       uint32_t wavePacketSize, // bytes
                       Time waveInterval,
                       double gpsAccuracyNs,
                       std::vector <double> rangesSq,           // m ^2
                       Ptr<WaveBsmStats> waveBsmStats,
                       Ptr<WaveBsmStats> aperiodicStats,
                       std::vector<int> * nodesMoving,
                       int chAccessMode,
                       Time txMaxDelay)
{
  NS_LOG_FUNCTION (this);

  m_perceptionPhaseRv = CreateObject<UniformRandomVariable> ();
  m_unirv = CreateObject<UniformRandomVariable> ();
  m_aperiodicIntervalRv = CreateObject<ExponentialRandomVariable> ();
  m_aperiodicPacketSizeRv = CreateObject<UniformRandomVariable> ();

  m_TotalSimTime = totalTime;
  m_wavePacketSize = wavePacketSize;
  m_waveInterval = waveInterval;
  m_gpsAccuracyNs = gpsAccuracyNs;
  int size = rangesSq.size ();
  m_waveBsmStats = waveBsmStats;
  m_aperiodicStats = aperiodicStats;
  m_nodesMoving = nodesMoving;
  m_chAccessMode = chAccessMode;
  m_txSafetyRangesSq.clear ();
  m_txSafetyRangesSq.resize (size, 0);

  for (int index = 0; index < size; index++)
    {
      // stored as square of value, for optimization
      m_txSafetyRangesSq[index] = rangesSq[index];
    }

  m_adhocTxInterfaces = &i;
  m_nodeId = nodeId;
  m_txMaxDelay = txMaxDelay;
  m_variableAperiodicPacketSize =
    RunNumber::GetInstance ().GetVariablePacketSizeEna ();
}

void
BsmApplication::GenerateWaveTraffic (Ptr<Socket> socket, uint32_t pktSize,
                                     uint32_t pktCount, Time pktInterval,
                                     uint32_t sendingNodeId)
{
  NS_LOG_FUNCTION (this);

  // more packets to send?
  if (pktCount > 0)
    {
      // for now, we cannot tell if each node has
      // started mobility.  so, as an optimization
      // only send if  this node is moving
      // if not, then skip
      int txNodeId = sendingNodeId;
      Ptr<Node> txNode = GetNode (txNodeId);
      Ptr<MobilityModel> txPosition = txNode->GetObject<MobilityModel> ();
      NS_ASSERT (txPosition != 0);

      int senderMoving = m_nodesMoving->at (txNodeId);
      if (senderMoving != 0)
        {
          // Tag the application enqueue time so end-to-end queue/MAC delay is
          // measurable on the receiver, as in the original SATMAC program.
          Ptr<Packet> packet = Create<Packet> (pktSize);
          BsmTimeTag timeTag;
          timeTag.setSendingTimeUs (
            static_cast<uint32_t> (Simulator::Now ().GetMicroSeconds ()));
          packet->AddPacketTag (timeTag);

          // A slot-group window disables the TDMA device at the network
          // ingress.  Periodic traffic must nevertheless remain queued for
          // the next owned TDMA broadcast slot.  Temporarily reopening the
          // ingress is safe here: WifiNetDevice::Send only enqueues into
          // TdmaSatmac; it does not grant an immediate PHY transmission.
          const bool bufferedDuringCsma =
            m_macLayerController->GetCurrentDevice () == m_csmaDevice;
          if (bufferedDuringCsma)
            {
              m_tdmaDevice->SetSendEnabled (true);
            }
          const int sent = socket->Send (packet);
          if (bufferedDuringCsma)
            {
              m_tdmaDevice->SetSendEnabled (false);
            }

          NS_LOG_DEBUG ("[PeriodicEnqueue] node=" << txNodeId
                        << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                        << " bufferedDuringCsma=" << bufferedDuringCsma
                        << " sent=" << sent);

          if (sent != static_cast<int> (pktSize))
            {
              NS_LOG_WARN ("Periodic packet could not be queued on TDMA for node "
                           << txNodeId);
            }
          else
            {
              EnsureCounterSize (static_cast<uint32_t> (txNodeId));
              ++g_periodicNodeTx[txNodeId];
              m_waveBsmStats->IncTxPktCount ();
              m_waveBsmStats->IncTxByteCount (pktSize);
              int wavePktsSent = m_waveBsmStats->GetTxPktCount ();
              if ((m_waveBsmStats->GetLogging () != 0) &&
                  ((wavePktsSent % 1000) == 0))
                {
                  NS_LOG_UNCOND ("Sending WAVE pkt # " << wavePktsSent );
                }
              CountExpectedReceivers (txNode, m_waveBsmStats);
            }
        }

      // every BSM must be scheduled with a tx time delay
      // of +/- (5) ms.  See comments in StartApplication().
      // we handle this as a tx delay of [0..10] ms
      // from the start of the pktInterval boundary
      uint32_t d_ns = static_cast<uint32_t> (m_txMaxDelay.GetInteger ());
      Time txDelay = NanoSeconds (m_unirv->GetInteger (0, d_ns));

      // do not want the tx delay to be cumulative, so
      // deduct the previous delay value.  thus we adjust
      // to schedule the next event at the next pktInterval,
      // plus some new [0..10] ms tx delay
      Time txTime = pktInterval - m_prevTxDelay + txDelay;
      m_prevTxDelay = txDelay;

      Simulator::ScheduleWithContext (socket->GetNode ()->GetId (),
                                      txTime, &BsmApplication::GenerateWaveTraffic, this,
                                      socket, pktSize, pktCount - 1, pktInterval,  socket->GetNode ()->GetId ());
    }
  else
    {
      socket->Close ();
    }
}

void
BsmApplication::GenerateAperiodicTraffic ()
{
  NS_LOG_FUNCTION (this);

  if (!m_enableAperiodicTraffic || Simulator::Now () >= m_TotalSimTime)
    {
      return;
    }

  const int txNodeId = m_nodeId;
  Ptr<Node> txNode = GetNode (txNodeId);
  Ptr<MobilityModel> txPosition = txNode->GetObject<MobilityModel> ();
  NS_ASSERT (txPosition != 0);

  if (m_nodesMoving->at (txNodeId) != 0)
    {
      // Match the LAHMAC traffic model: periodic BSMs remain fixed-size while
      // an aperiodic payload is selected uniformly from 200..1200 B in 200 B
      // steps when variable packet sizing is enabled.
      uint32_t packetSize = m_wavePacketSize;
      if (m_variableAperiodicPacketSize)
        {
          packetSize = 200 * (m_aperiodicPacketSizeRv->GetInteger (0, 5) + 1);
        }
      Ptr<Packet> packet = Create<Packet> (packetSize);
      BsmTimeTag timeTag;
      timeTag.setSendingTimeUs (
        static_cast<uint32_t> (Simulator::Now ().GetMicroSeconds ()));
      packet->AddPacketTag (timeTag);
      AperiodicTag aperiodicTag;
      packet->AddPacketTag (aperiodicTag);

      Ptr<WifiNetDevice> currentDevice = m_macLayerController->GetCurrentDevice ();
      Ptr<Socket> socket;
      bool usingCsma = false;
      if (currentDevice == m_csmaDevice)
        {
          socket = m_csmaSocket;
          usingCsma = true;
          ++g_aperiodicAttemptOnCsma;
        }
      else
        {
          // The controller starts on TDMA; an aperiodic packet queued here is
          // what triggers the existing slot-group code to move it to CSMA.
          socket = m_tdmaSocket;
          ++g_aperiodicAttemptOnTdma;
        }

      const int sent = socket->Send (packet);
      NS_LOG_DEBUG ("[AperiodicSend] node=" << txNodeId
                    << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                    << " packetSize=" << packetSize
                    << " device=" << (usingCsma ? "CSMA" : "TDMA")
                    << " sent=" << sent);
      if (sent != static_cast<int> (packetSize))
        {
          if (usingCsma)
            {
              ++g_aperiodicSendFailOnCsma;
            }
          else
            {
              ++g_aperiodicSendFailOnTdma;
            }
        }

      EnsureCounterSize (static_cast<uint32_t> (txNodeId));
      ++g_aperiodicNodeTx[txNodeId];
      m_aperiodicStats->IncTxPktCount ();
      m_aperiodicStats->IncTxByteCount (packetSize);
      CountExpectedReceivers (txNode, m_aperiodicStats);
    }

  Time nextInterval = GetAperiodicRandomInterval ();
  if (Simulator::Now () + nextInterval < m_TotalSimTime)
    {
      Simulator::ScheduleWithContext (m_node->GetId (),
                                      nextInterval,
                                      &BsmApplication::GenerateAperiodicTraffic,
                                      this);
    }
}

Time
BsmApplication::GetAperiodicRandomInterval ()
{
  NS_ASSERT (m_aperiodicIntervalRv != 0);
  const double meanMs = m_aperiodicExponentialMean.GetMilliSeconds ();
  const double exponentialMs = meanMs > 0.0
                                 ? m_aperiodicIntervalRv->GetValue (meanMs, 0.0)
                                 : 0.0;
  return m_aperiodicBaseInterval + MilliSeconds (exponentialMs);
}

void
BsmApplication::CountExpectedReceivers (Ptr<Node> txNode,
                                        Ptr<WaveBsmStats> stats)
{
  const int txNodeId = txNode->GetId ();
  const int nRxNodes = m_adhocTxInterfaces->GetN ();
  for (int i = 0; i < nRxNodes; ++i)
    {
      Ptr<Node> rxNode = GetNode (i);
      const int rxNodeId = rxNode->GetId ();
      if (rxNodeId == txNodeId || m_nodesMoving->at (rxNodeId) != 1)
        {
          continue;
        }

      Ptr<MobilityModel> rxPosition = rxNode->GetObject<MobilityModel> ();
      NS_ASSERT (rxPosition != 0);
      const double distSq = MobilityHelper::GetDistanceSquaredBetween (txNode, rxNode);
      if (distSq <= 0.0)
        {
          continue;
        }
      for (std::size_t index = 0; index < m_txSafetyRangesSq.size (); ++index)
        {
          if (distSq <= m_txSafetyRangesSq[index])
            {
              stats->IncExpectedRxPktCount (static_cast<int> (index) + 1);
            }
        }
    }
}

void BsmApplication::ReceiveWavePacket (Ptr<Socket> socket)
{
  NS_LOG_FUNCTION (this);

  Ptr<Packet> packet;
  Address senderAddr;
  while ((packet = socket->RecvFrom (senderAddr)))
    {
      Ptr<Node> rxNode = socket->GetNode ();

      if (InetSocketAddress::IsMatchingType (senderAddr))
        {
          InetSocketAddress addr = InetSocketAddress::ConvertFrom (senderAddr);
          int nodes = m_adhocTxInterfaces->GetN ();
          for (int i = 0; i < nodes; i++)
            {
              if (addr.GetIpv4 () == m_adhocTxInterfaces->GetAddress (i) )
                {
                  Ptr<Node> txNode = GetNode (i);
                  AperiodicTag aperiodicTag;
                  const bool isAperiodic = packet->PeekPacketTag (aperiodicTag);
                  BsmTimeTag timeTag;
                  if (packet->PeekPacketTag (timeTag))
                    {
                      const uint32_t nowUs = static_cast<uint32_t> (
                        Simulator::Now ().GetMicroSeconds ());
                      Ptr<WaveBsmStats> stats = isAperiodic
                                                ? m_aperiodicStats
                                                : m_waveBsmStats;
                      stats->LogPktRecvDeltaTimeUs (
                        static_cast<int> (nowUs - timeTag.getSendingTimeUs ()));
                    }
                  EnsureCounterSize (rxNode->GetId ());
                  if (isAperiodic)
                    {
                      HandleReceivedAperiodicPacket (txNode, rxNode);
                      ++g_aperiodicNodeRx[rxNode->GetId ()];
                    }
                  else
                    {
                      HandleReceivedBsmPacket (txNode, rxNode);
                      ++g_periodicNodeRx[rxNode->GetId ()];
                    }
                  break;
                }
            }
        }
    }
}

void
BsmApplication::GeneratePerceptionDemand ()
{
  if (!m_enablePerceptionDemand || m_node == nullptr || m_node->GetNDevices () == 0)
    {
      return;
    }

  Ptr<WifiNetDevice> wifi = DynamicCast<WifiNetDevice> (m_node->GetDevice (0));
  Ptr<OcbWifiMac> mac = wifi ? DynamicCast<OcbWifiMac> (wifi->GetMac ()) : nullptr;
  Ptr<TdmaSatmac> satmac = mac ? DynamicCast<TdmaSatmac> (mac->GetTdmaObject ()) : nullptr;
  if (satmac)
    {
      NS_ABORT_MSG_IF (m_perceptionRequiredSlots != 1 &&
                       m_perceptionRequiredSlots != 5 && m_perceptionRequiredSlots != 10,
                       "PerceptionRequiredSlots must be 1, 5 or 10");
      satmac->RequestPerception (m_perceptionRequiredSlots);
    }

  if (m_perceptionInterval.IsStrictlyPositive () &&
      Simulator::Now () + m_perceptionInterval < m_TotalSimTime)
    {
      Simulator::Schedule (m_perceptionInterval,
                           &BsmApplication::GeneratePerceptionDemand,
                           this);
    }
}

void
BsmApplication::ResetPeriodicNodeCounters ()
{
  g_periodicNodeTx.clear ();
  g_periodicNodeRx.clear ();
  g_aperiodicNodeTx.clear ();
  g_aperiodicNodeRx.clear ();
  g_aperiodicAttemptOnTdma = 0;
  g_aperiodicAttemptOnCsma = 0;
  g_aperiodicSendFailOnTdma = 0;
  g_aperiodicSendFailOnCsma = 0;
}

uint64_t BsmApplication::GetPeriodicNodeTxCount (uint32_t nodeId) { return CounterAt (g_periodicNodeTx, nodeId); }
uint64_t BsmApplication::GetPeriodicNodeRxCount (uint32_t nodeId) { return CounterAt (g_periodicNodeRx, nodeId); }
uint64_t BsmApplication::GetAperiodicNodeTxCount (uint32_t nodeId) { return CounterAt (g_aperiodicNodeTx, nodeId); }
uint64_t BsmApplication::GetAperiodicNodeRxCount (uint32_t nodeId) { return CounterAt (g_aperiodicNodeRx, nodeId); }
uint64_t BsmApplication::GetAperiodicAttemptOnTdmaCount () { return g_aperiodicAttemptOnTdma; }
uint64_t BsmApplication::GetAperiodicAttemptOnCsmaCount () { return g_aperiodicAttemptOnCsma; }
uint64_t BsmApplication::GetAperiodicSendFailOnTdmaCount () { return g_aperiodicSendFailOnTdma; }
uint64_t BsmApplication::GetAperiodicSendFailOnCsmaCount () { return g_aperiodicSendFailOnCsma; }

void BsmApplication::HandleReceivedBsmPacket (Ptr<Node> txNode,
                                              Ptr<Node> rxNode)
{
  NS_LOG_FUNCTION (this);

  m_waveBsmStats->IncRxPktCount ();
  m_waveBsmStats->LogPktRecvTime2Map (txNode->GetId (), rxNode->GetId ());

  Ptr<MobilityModel> rxPosition = rxNode->GetObject<MobilityModel> ();
  NS_ASSERT (rxPosition != 0);
  // confirm that the receiving node
  // has also started moving in the scenario
  // if it has not started moving, then
  // it is not a candidate to receive a packet
  int rxNodeId = rxNode->GetId ();
  int receiverMoving = m_nodesMoving->at (rxNodeId);
  if (receiverMoving == 1)
    {
      double rxDistSq = MobilityHelper::GetDistanceSquaredBetween (rxNode, txNode);
      if (rxDistSq > 0.0)
        {
          int rangeCount = m_txSafetyRangesSq.size ();
          for (int index = 1; index <= rangeCount; index++)
            {
              if (rxDistSq <= m_txSafetyRangesSq[index - 1])
                {
                  m_waveBsmStats->IncRxPktInRangeCount (index);
                }
            }
        }
    }
}

void
BsmApplication::HandleReceivedAperiodicPacket (Ptr<Node> txNode,
                                               Ptr<Node> rxNode)
{
  NS_LOG_FUNCTION (this);

  m_aperiodicStats->IncRxPktCount ();
  m_aperiodicStats->LogPktRecvTime2Map (txNode->GetId (), rxNode->GetId ());

  Ptr<MobilityModel> rxPosition = rxNode->GetObject<MobilityModel> ();
  NS_ASSERT (rxPosition != 0);
  const int rxNodeId = rxNode->GetId ();
  if (m_nodesMoving->at (rxNodeId) != 1)
    {
      return;
    }

  const double rxDistSq = MobilityHelper::GetDistanceSquaredBetween (rxNode, txNode);
  if (rxDistSq <= 0.0)
    {
      return;
    }
  for (std::size_t index = 0; index < m_txSafetyRangesSq.size (); ++index)
    {
      if (rxDistSq <= m_txSafetyRangesSq[index])
        {
          m_aperiodicStats->IncRxPktInRangeCount (static_cast<int> (index) + 1);
        }
    }
}

int64_t
BsmApplication::AssignStreams (int64_t streamIndex)
{
  NS_LOG_FUNCTION (this);

  NS_ASSERT (m_unirv);  // should be set by Setup() prevoiusly
  NS_ASSERT (m_aperiodicIntervalRv);
  NS_ASSERT (m_aperiodicPacketSizeRv);
  NS_ASSERT (m_perceptionPhaseRv);
  // 独立随机流，不消耗周期通信或非周期业务原有的随机序列。
  m_perceptionPhaseRv->SetStream (
    streamIndex + 3 * static_cast<int64_t> (m_adhocTxInterfaces->GetN ()));
  m_unirv->SetStream (streamIndex);
  // Keep the pre-existing periodic stream sequence (0..N-1) unchanged and
  // place the new aperiodic streams in the following non-overlapping block.
  m_aperiodicIntervalRv->SetStream (
    streamIndex + static_cast<int64_t> (m_adhocTxInterfaces->GetN ()));
  m_aperiodicPacketSizeRv->SetStream (
    streamIndex + 2 * static_cast<int64_t> (m_adhocTxInterfaces->GetN ()));

  return 1;
}

Ptr<Node>
BsmApplication::GetNode (int id)
{
  NS_LOG_FUNCTION (this);

  std::pair<Ptr<Ipv4>, uint32_t> interface = m_adhocTxInterfaces->Get (id);
  Ptr<Ipv4> pp = interface.first;
  Ptr<Node> node = pp->GetObject<Node> ();

  return node;
}

Ptr<NetDevice>
BsmApplication::GetNetDevice (int id)
{
  NS_LOG_FUNCTION (this);

  std::pair<Ptr<Ipv4>, uint32_t> interface = m_adhocTxInterfaces->Get (id);
  NS_ASSERT (interface.first != 0);
  return interface.first->GetNetDevice (interface.second);
}

} // namespace ns3
