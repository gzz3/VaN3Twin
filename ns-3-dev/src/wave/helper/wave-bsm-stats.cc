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


#include "ns3/wave-bsm-stats.h"
#include "ns3/integer.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("WaveBsmStats");

WaveBsmStats::WaveBsmStats ()
  : m_wavePktSendCount (0),
    m_waveByteSendCount (0),
    m_wavePktReceiveCount (0),
    m_log (0),
    m_lateDropCount (0)
{
  m_wavePktExpectedReceiveCounts.resize (10, 0);
  m_wavePktInCoverageReceiveCounts.resize (10, 0);
  m_waveTotalPktExpectedReceiveCounts.resize (10, 0);
  m_waveTotalPktInCoverageReceiveCounts.resize (10, 0);
}

/* static */
TypeId
WaveBsmStats::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::WaveBsmStats")
    .SetParent<Object> ()
    .SetGroupName ("Stats")
    .AddConstructor<WaveBsmStats> ()
    ;
  return tid;
}

void
WaveBsmStats::IncTxPktCount ()
{
  m_wavePktSendCount++;
}

int
WaveBsmStats::GetTxPktCount ()
{
  return m_wavePktSendCount;
}

void
WaveBsmStats::IncExpectedRxPktCount (int index)
{
  m_wavePktExpectedReceiveCounts[index - 1]++;
  m_waveTotalPktExpectedReceiveCounts[index - 1]++;
}

void
WaveBsmStats::IncRxPktCount ()
{
  m_wavePktReceiveCount++;
}

void
WaveBsmStats::IncRxPktInRangeCount (int index)
{
  m_wavePktInCoverageReceiveCounts[index - 1]++;
  m_waveTotalPktInCoverageReceiveCounts[index - 1]++;
}

int
WaveBsmStats::GetRxPktCount ()
{
  return m_wavePktReceiveCount;
}

int
WaveBsmStats::GetExpectedRxPktCount (int index)
{
  return m_wavePktExpectedReceiveCounts[index - 1];
}

int
WaveBsmStats::GetRxPktInRangeCount (int index)
{
  return m_wavePktInCoverageReceiveCounts[index - 1];
}

void
WaveBsmStats::SetTxPktCount (int count)
{
  m_wavePktSendCount = count;
}

void
WaveBsmStats::SetRxPktCount (int count)
{
  m_wavePktReceiveCount = count;
}

void
WaveBsmStats::IncTxByteCount (int bytes)
{
  m_waveByteSendCount += bytes;
}

int
WaveBsmStats::GetTxByteCount ()
{
  return m_waveByteSendCount;
}

double
WaveBsmStats::GetBsmPdr (int index)
{
  double pdr = 0.0;

  if (m_wavePktExpectedReceiveCounts[index - 1] > 0)
    {
      pdr = (double) m_wavePktInCoverageReceiveCounts[index - 1] / (double) m_wavePktExpectedReceiveCounts[index - 1];
      // due to node movement, it is
      // possible to receive a packet that is not slightly "within range" that was
      // transmitted at the time when the nodes were slightly "out of range"
      // thus, prevent overflow of PDR > 100%
      if (pdr > 1.0)
        {
          pdr = 1.0;
        }
    }

  return pdr;
}

double
WaveBsmStats::GetCumulativeBsmPdr (int index)
{
  double pdr = 0.0;

  if (m_waveTotalPktExpectedReceiveCounts[index - 1] > 0)
    {
      pdr = (double) m_waveTotalPktInCoverageReceiveCounts[index - 1] / (double) m_waveTotalPktExpectedReceiveCounts[index - 1];
      // due to node movement, it is
      // possible to receive a packet that is not slightly "within range" that was
      // transmitted at the time when the nodes were slightly "out of range"
      // thus, prevent overflow of PDR > 100%
      if (pdr > 1.0)
        {
          pdr = 1.0;
        }
    }

  return pdr;
}

void
WaveBsmStats::SetLogging (int log)
{
  m_log = log;
}

int
WaveBsmStats::GetLogging ()
{
  return m_log;
}

void
WaveBsmStats::SetExpectedRxPktCount (int index, int count)
{
  m_wavePktExpectedReceiveCounts[index - 1] = count;
}

void
WaveBsmStats::SetRxPktInRangeCount (int index, int count)
{
  m_wavePktInCoverageReceiveCounts[index - 1] = count;
}

void
WaveBsmStats::ResetTotalRxPktCounts (int index)
{
  m_waveTotalPktInCoverageReceiveCounts[index - 1] = 0;
  m_waveTotalPktExpectedReceiveCounts[index - 1] = 0;
}

void
WaveBsmStats::LogPktRecvTime2Map (int txNodeId, int rxNodeId)
{
  m_pktReceiveTimes[txNodeId][rxNodeId].push_back (
      static_cast<int> (Simulator::Now ().GetMicroSeconds ()));
}

double
WaveBsmStats::GetPIR (int* max, int* min)
{
  int64_t sum = 0;
  int count = 0;
  int maximum = 0;
  int minimum = 0;

  for (const auto& txEntry : m_pktReceiveTimes)
    {
      for (const auto& rxEntry : txEntry.second)
        {
          const auto& times = rxEntry.second;
          for (std::size_t i = 1; i < times.size (); ++i)
            {
              int gap = times[i] - times[i - 1];
              sum += gap;
              maximum = std::max (maximum, gap);
              minimum = count == 0 ? gap : std::min (minimum, gap);
              ++count;
            }
        }
    }

  if (count == 0)
    {
      *max = -1;
      *min = -1;
      return -1.0;
    }

  *max = maximum;
  *min = minimum;
  return std::round (static_cast<double> (sum) / count);
}

void
WaveBsmStats::ResetRecvTimeMap ()
{
  m_pktReceiveTimes.clear ();
}

void
WaveBsmStats::LogPktRecvDeltaTimeUs (int delta)
{
  m_pktRecvDeltaTimeUs.push_back (delta);
}

uint64_t
WaveBsmStats::GetPktRecvDeltaTimeUs (int* max, int* min)
{
  if (m_pktRecvDeltaTimeUs.empty ())
    {
      *max = -1;
      *min = -1;
      return static_cast<uint64_t> (-1);
    }

  uint64_t sum = 0;
  for (int delta : m_pktRecvDeltaTimeUs)
    {
      sum += static_cast<uint64_t> (delta);
    }
  *max = *std::max_element (m_pktRecvDeltaTimeUs.begin (), m_pktRecvDeltaTimeUs.end ());
  *min = *std::min_element (m_pktRecvDeltaTimeUs.begin (), m_pktRecvDeltaTimeUs.end ());
  return sum / m_pktRecvDeltaTimeUs.size ();
}

void
WaveBsmStats::ResetPktRecvDeltaTimeUs ()
{
  m_pktRecvDeltaTimeUs.clear ();
}

std::vector<int>*
WaveBsmStats::GetPktRecvDeltaTimeUs_vec ()
{
  return &m_pktRecvDeltaTimeUs;
}

int
WaveBsmStats::GetLateDropCount () const
{
  return m_lateDropCount;
}

void
WaveBsmStats::SetLateDropCount (int count)
{
  m_lateDropCount = count;
}

void
WaveBsmStats::IncLateDropCount ()
{
  ++m_lateDropCount;
}

} // namespace ns3
