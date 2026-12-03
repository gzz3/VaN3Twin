/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "ns3/assert.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "tdma-satmac.h"
#include "tdma-mac.h"
#include "tdma-mac-low.h"
#include "satmac-packet.h"
#include "ns3/abort.h"
#include "ns3/integer.h"
#include "ns3/double.h"
#include "ns3/string.h"
#include "ns3/wifi-utils.h"
#include <map>

#include <string>
#include <sstream>
#include <fstream>
#include "ns3/mobility-module.h"
//#include "ns3/random-variable-stream.h"
//#include "ns3/rng-seed-manager.h"

#include "ns3/node-list.h"
#include "ns3/ipv4.h"
#include "ns3/ipv4-interface.h"
#include "ns3/arp-cache.h"
#include "SlotGroupTag.h"
#include "SlotGroupHeader.h"
#include "AperiodicTag.h"
#include "GeohashHelper.h"
#include <random>
#include <vector>
#include "run_number.h"
#include <sys/stat.h>  // 用于 mkdir
#include "bsm-timetag.h"
#include "ns3/MacLayerController.h"
#include "ns3/wifi-net-device.h"



NS_LOG_COMPONENT_DEFINE ("TdmaSatmac");


#define MY_DEBUG(x) \
  NS_LOG_DEBUG (Simulator::Now () << " " << this << " " << x)

namespace ns3 {

static uint64_t g_slotGroupStartCount = 0;
static uint64_t g_slotGroupHandlerEnterCount = 0;
static uint64_t g_checkIsNeedSgCallCount = 0;
static uint64_t g_checkIsNeedSgTrueCount = 0;
static uint64_t g_refreshRunConfigCallCount = 0;
static uint64_t g_refreshRunConfigExplicitBypassCount = 0;
static uint64_t g_slotGroupEnabledAtFiCount = 0;
static uint64_t g_slotGroupDisabledAtFiCount = 0;
static uint64_t g_generateSendFiPacketCount = 0;
static uint64_t g_nodeListenStateCount = 0;
static uint64_t g_nodeWaitRequestStateCount = 0;
static uint64_t g_nodeRequestStateCount = 0;
static uint64_t g_nodeWorkFiStateCount = 0;
static uint64_t g_initializeCallCount = 0;
static uint64_t g_startCallCount = 0;
static uint64_t g_slotHandlerEnterCount = 0;
static uint64_t g_startPtrMismatchCount = 0;
static uint64_t g_slotHandlerPtrMismatchCount = 0;
static uintptr_t g_firstStartPtr = 0;
static uintptr_t g_firstSlotgroupHandlerPtr = 0;
static uintptr_t g_firstSlotHandlerPtr = 0;
NS_OBJECT_ENSURE_REGISTERED (TdmaSatmac);

Time
TdmaSatmac::GetDefaultSlotTime (void)
{
  return MicroSeconds (1000);
}

Time
TdmaSatmac::GetDefaultGuardTime (void)
{
  return MicroSeconds (5);
}

DataRate
TdmaSatmac::GetDefaultDataRate (void)
{
  NS_LOG_DEBUG ("Setting default");
  return DataRate ("12000000b/s");
}

int TdmaSatmac::GetDefaultFrameLen(void) 
{
  return 64;
}

int TdmaSatmac::GetDefaultSlotLife(void) 
{
  return 3;
}

int TdmaSatmac::GetDefaultC3HThreshold(void) 
{
  return 2;
}
int TdmaSatmac::GetDefaultAdjThreshold(void) 
{
  return 5;
}
int TdmaSatmac::GetDefaultRandomBchIfSingle(void) 
{
  return 1;
}

int TdmaSatmac::GetDefaultChooseBchRandomSwitch(void)
{
  return 1;
}

int TdmaSatmac::GetDefaultAdjEnable(void) 
{
  return 1;
}
int TdmaSatmac::GetDefaultAdjFrameEnable(void)
{
  return 1;
}

int TdmaSatmac::GetDefaultAdjFrameLowerBound(void)
{
  return 32;
}

int TdmaSatmac::GetDefaultAdjFrameUpperBound(void) 
{
  return 128;
}

int TdmaSatmac::GetDefaultSlotMemory(void) 
{
  return 1;
}
double TdmaSatmac::GetDefaultFrameadjCutRatioEhs()
{
	return 0.6;
}
double TdmaSatmac::GetDefaultFrameadjCutRatioThs()
{
	return 0.4;
}
double TdmaSatmac::GetDefaultFrameadjExpRatio()
{
	return 0.9;
}
/*************************************************************
 * Tdma Controller Class Functions
 ************************************************************/
TypeId
TdmaSatmac::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3:TdmaSatmac")
    .SetParent<TdmaMac> ()
    .AddConstructor<TdmaSatmac> ()
    .AddAttribute ("DataRate",
                   "The default data rate for point to point links",
                   DataRateValue (GetDefaultDataRate ()),
                   MakeDataRateAccessor (&TdmaSatmac::SetDataRate,
                                         &TdmaSatmac::GetDataRate),
                   MakeDataRateChecker ())
    .AddAttribute ("SlotTime", "The duration of a Slot in microseconds.",
                   TimeValue (GetDefaultSlotTime ()),
                   MakeTimeAccessor (&TdmaSatmac::SetSlotTime,
                                     &TdmaSatmac::GetSlotTime),
                   MakeTimeChecker ())
    .AddAttribute ("GuardTime", "GuardTime between TDMA slots in microseconds.",
                   TimeValue (GetDefaultGuardTime ()),
                   MakeTimeAccessor (&TdmaSatmac::SetGuardTime,
                                     &TdmaSatmac::GetGuardTime),
                   MakeTimeChecker ())
    .AddAttribute ("InterFrameTime", "The wait time between consecutive tdma frames.",
                   TimeValue (MicroSeconds (0)),
                   MakeTimeAccessor (&TdmaSatmac::SetInterFrameTimeInterval,
                                     &TdmaSatmac::GetInterFrameTimeInterval),
                   MakeTimeChecker ())

//	  .AddAttribute ("STI", "",
//					 IntegerValue (-1),
//					 MakeIntegerAccessor (&TdmaSatmac::SetGlobalSti,
//									   &TdmaSatmac::GetGlobalSti),
//					 MakeIntegerChecker<int> (0,9999))
	  .AddAttribute ("FrameLen", "",
					 IntegerValue (GetDefaultFrameLen()),
					 MakeIntegerAccessor (&TdmaSatmac::SetFrameLen,
									   &TdmaSatmac::GetFrameLen),
					 MakeIntegerChecker<int> (1,129))
	  .AddAttribute ("SlotLife", "",
					 IntegerValue (GetDefaultSlotLife()),
					 MakeIntegerAccessor (&TdmaSatmac::SetSlotLife,
									   &TdmaSatmac::GetSlotLife),
					 MakeIntegerChecker<int> (0,20))
	  .AddAttribute ("C3HThreshold", "",
					 IntegerValue (GetDefaultC3HThreshold()),
					 MakeIntegerAccessor (&TdmaSatmac::SetC3HThreshold,
									   &TdmaSatmac::GetC3HThreshold),
					 MakeIntegerChecker<int> (0,10))
	  .AddAttribute ("AdjThreshold", "",
					 IntegerValue (GetDefaultAdjThreshold()),
					 MakeIntegerAccessor (&TdmaSatmac::SetAdjThreshold,
									   &TdmaSatmac::GetAdjThreshold),
					 MakeIntegerChecker<int> (0,50))
	  .AddAttribute ("RandomBchIfSingle", "",
					 IntegerValue (GetDefaultRandomBchIfSingle()),
					 MakeIntegerAccessor (&TdmaSatmac::SetRandomBchIfSingle,
									   &TdmaSatmac::GetRandomBchIfSingle),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("ChooseBchRandomSwitch", "",
					 IntegerValue (GetDefaultChooseBchRandomSwitch()),
					 MakeIntegerAccessor (&TdmaSatmac::setChooseBchRandomSwitch,
									   &TdmaSatmac::getChooseBchRandomSwitch),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("VemacMode", "",
					 IntegerValue (0),
					 MakeIntegerAccessor (&TdmaSatmac::setVemacMode,
									   &TdmaSatmac::getVemacMode),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("AdjEnable", "",
					 IntegerValue (GetDefaultAdjEnable()),
					 MakeIntegerAccessor (&TdmaSatmac::SetAdjEnable,
									   &TdmaSatmac::GetAdjEnable),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("AdjFrameEnable", "",
					 IntegerValue (GetDefaultAdjFrameEnable()),
					 MakeIntegerAccessor (&TdmaSatmac::SetAdjFrameEnable,
									   &TdmaSatmac::GetAdjFrameEnable),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("AdjFrameLowerBound", "",
					 IntegerValue (GetDefaultAdjFrameLowerBound()),
					 MakeIntegerAccessor (&TdmaSatmac::SetAdjFrameLowerBound,
									   &TdmaSatmac::GetAdjFrameLowerBound),
					 MakeIntegerChecker<int> (0,129))
	  .AddAttribute ("AdjFrameUpperBound", "",
					 IntegerValue (GetDefaultAdjFrameUpperBound()),
					 MakeIntegerAccessor (&TdmaSatmac::SetAdjFrameUpperBound,
									   &TdmaSatmac::GetAdjFrameUpperBound),
					 MakeIntegerChecker<int> (0,129))
	  .AddAttribute ("SlotMemory", "",
					 IntegerValue (GetDefaultSlotMemory()),
					 MakeIntegerAccessor (&TdmaSatmac::SetSlotMemory,
									   &TdmaSatmac::GetSlotMemory),
					 MakeIntegerChecker<int> (0,1))
	  .AddAttribute ("FrameadjExpRatio", "",
					 DoubleValue (GetDefaultFrameadjExpRatio()),
					 MakeDoubleAccessor (&TdmaSatmac::setFrameadjExpRatio,
									   &TdmaSatmac::getFrameadjExpRatio),
					 MakeDoubleChecker<double> (0,1))
	  .AddAttribute ("FrameadjCutRatioThs", "",
					 DoubleValue (GetDefaultFrameadjCutRatioThs()),
					 MakeDoubleAccessor (&TdmaSatmac::setFrameadjCutRatioThs,
									   &TdmaSatmac::getFrameadjCutRatioThs),
					 MakeDoubleChecker<double> (0,1))
	  .AddAttribute ("FrameadjCutRatioEhs", "",
					 DoubleValue (GetDefaultFrameadjCutRatioEhs()),
					 MakeDoubleAccessor (&TdmaSatmac::setFrameadjCutRatioEhs,
									   &TdmaSatmac::getFrameadjCutRatioEhs),
					 MakeDoubleChecker<double> (0,1))
	  .AddAttribute ("LPFTraceFile", "",
					 StringValue ("lpf-output.txt"),
					 MakeStringAccessor (&TdmaSatmac::setTraceOutFile),
					 MakeStringChecker())

	// Added to trace the transmission of v2x message
	.AddTraceSource ("BCHTrace",
					 "trace to track the announcement of bch messages",
					 MakeTraceSourceAccessor (&TdmaSatmac::m_BCHTrace),
					 "ns3::TdmaSatmac::BCHTracedCallback")
  ;
  return tid;
}

TdmaSatmac::TdmaSatmac ()
{
  global_sti = 599;
  NS_LOG_FUNCTION (this);
  //m_traceOutFile = "lpf-output.txt";
  m_wifimaclow_flag = 0;
  m_low = CreateObject<TdmaMacLow> ();
  m_queue = CreateObject<TdmaMacQueue> ();
  m_queue->SetTdmaMacTxDropCallback (MakeCallback (&TdmaSatmac::NotifyTxDrop, this));
  m_uniformRandomVariable = CreateObject<UniformRandomVariable> ();

  m_transmissionListener = new TransmissionListenerUseless ();

  adj_single_slot_ena_ = 0;
  bch_slot_lock_ = 5;
  adj_ena_ = 1;
  adj_free_threshold_ = 5;
  adj_frame_ena_ = 1;
  adj_frame_lower_bound_  = 32;
  adj_frame_upper_bound_ = 128;
  slot_memory_ = 1;
  frameadj_cut_ratio_ths_ = 0.4;
  frameadj_cut_ratio_ehs_ = 0.6;
  frameadj_exp_ratio_ = 0.9;
  testmode_init_flag_ = 0;
  random_bch_if_single_switch_ = 0;
  choose_bch_random_switch_ = 1;
  slot_adj_candidate_ = -1;

  vemac_mode_ = 0;


//  frameadj_cut_ratio_ths_ = 0.4;
//  frameadj_cut_ratio_ehs_ = 0.6;
//  frameadj_exp_ratio_ = 0.9;

  m_queue->SetMacPtr (this);
  m_low->SetRxCallback (MakeCallback (&TdmaSatmac::Receive, this));
  m_channel_utilization_OutFile = "channel_utilization.txt";

  //初始化感知
  m_perceptionQueueLimit = 8;
  m_perceptionMaxDelay = MilliSeconds (100);
  m_nextPerceptionSequence = 1;
  perception_request_count_ = 0;
  perception_accept_count_ = 0;
  perception_execute_count_ = 0;
  perception_interrupted_count_ = 0;
  perception_drop_queue_full_count_ = 0;
  perception_drop_timeout_count_ = 0;
  perception_total_wait_time_ = Seconds (0);
  perception_slot_num_ = -1;
  perception_slot_count_ = 0;
  perception_slot_valid_ = false;
  perception_two_hop_reuse_enabled_ = false;
  perception_two_hop_reuse_selection_count_ = 0;
  perception_invalid_one_hop_selection_count_ = 0;
  received_perception_fi_slot_count_ = 0;
  perception_resource_hold_frames_ = 5;
  perception_idle_frame_count_ = 0;
  perception_resource_release_count_ = 0;
  m_hasExplicitSlotGroupConfig = false;
  slotGroupWindowGeneration = 0;
  TdmaMac::DoInitialize ();
}

void
TdmaSatmac::ResetDebugCounters (void)
{
  g_slotGroupStartCount = 0;
  g_slotGroupHandlerEnterCount = 0;
  g_checkIsNeedSgCallCount = 0;
  g_checkIsNeedSgTrueCount = 0;
  g_refreshRunConfigCallCount = 0;
  g_refreshRunConfigExplicitBypassCount = 0;
  g_slotGroupEnabledAtFiCount = 0;
  g_slotGroupDisabledAtFiCount = 0;
  g_generateSendFiPacketCount = 0;
  g_nodeListenStateCount = 0;
  g_nodeWaitRequestStateCount = 0;
  g_nodeRequestStateCount = 0;
  g_nodeWorkFiStateCount = 0;
  g_initializeCallCount = 0;
  g_startCallCount = 0;
  g_slotHandlerEnterCount = 0;
  g_startPtrMismatchCount = 0;
  g_slotHandlerPtrMismatchCount = 0;
  g_firstStartPtr = 0;
  g_firstSlotgroupHandlerPtr = 0;
  g_firstSlotHandlerPtr = 0;
}

uint64_t
TdmaSatmac::GetSlotGroupStartCount (void)
{
  return g_slotGroupStartCount;
}

uint64_t
TdmaSatmac::GetSlotGroupHandlerEnterCount (void)
{
  return g_slotGroupHandlerEnterCount;
}

uint64_t
TdmaSatmac::GetCheckIsNeedSgCallCount (void)
{
  return g_checkIsNeedSgCallCount;
}

uint64_t
TdmaSatmac::GetCheckIsNeedSgTrueCount (void)
{
  return g_checkIsNeedSgTrueCount;
}

uint64_t
TdmaSatmac::GetRefreshRunConfigCallCount (void)
{
  return g_refreshRunConfigCallCount;
}

uint64_t
TdmaSatmac::GetRefreshRunConfigExplicitBypassCount (void)
{
  return g_refreshRunConfigExplicitBypassCount;
}

uint64_t
TdmaSatmac::GetSlotGroupEnabledAtFiCount (void)
{
  return g_slotGroupEnabledAtFiCount;
}

uint64_t
TdmaSatmac::GetSlotGroupDisabledAtFiCount (void)
{
  return g_slotGroupDisabledAtFiCount;
}

uint64_t
TdmaSatmac::GetGenerateSendFiPacketCount (void)
{
  return g_generateSendFiPacketCount;
}

uint64_t
TdmaSatmac::GetNodeListenStateCount (void)
{
  return g_nodeListenStateCount;
}

uint64_t
TdmaSatmac::GetNodeWaitRequestStateCount (void)
{
  return g_nodeWaitRequestStateCount;
}

uint64_t
TdmaSatmac::GetNodeRequestStateCount (void)
{
  return g_nodeRequestStateCount;
}

uint64_t
TdmaSatmac::GetNodeWorkFiStateCount (void)
{
  return g_nodeWorkFiStateCount;
}

uint64_t
TdmaSatmac::GetInitializeCallCount (void)
{
  return g_initializeCallCount;
}

uint64_t
TdmaSatmac::GetStartCallCount (void)
{
  return g_startCallCount;
}

uint64_t
TdmaSatmac::GetSlotHandlerEnterCount (void)
{
  return g_slotHandlerEnterCount;
}

uint64_t
TdmaSatmac::GetStartPtrMismatchCount (void)
{
  return g_startPtrMismatchCount;
}

uint64_t
TdmaSatmac::GetSlotHandlerPtrMismatchCount (void)
{
  return g_slotHandlerPtrMismatchCount;
}

TdmaSatmac::~TdmaSatmac ()
{
  m_channel = 0;
  m_bps = 0;
//  delete[] m_sg_info;
//  m_sg_info = NULL;
}

void
TdmaSatmac::Start (void)
{
  NS_LOG_FUNCTION (this);
  ResetLocalFeedback ();
  g_startCallCount++;
  uintptr_t thisPtr = reinterpret_cast<uintptr_t> (this);
  if (g_firstStartPtr == 0)
    {
      g_firstStartPtr = thisPtr;
    }
  else if (g_firstStartPtr != thisPtr)
    {
      g_startPtrMismatchCount++;
    }
  ClearPerceptionMove ();
  m_perceptionResourceState = PerceptionResourceState::NONE;
  m_perceptionAdvertised = false;
  m_perceptionClaimPrepared = false;
  ++m_perceptionGeneration;
  m_perceptionRequestFrame = 0;
  m_perceptionRetryAt = Seconds (0);
  total_slot_count_ = 0;
  slot_count_ = 0;
  // Match the original lahmac SATMAC startup semantics: all nodes use slot 1
  // as the initial state-machine trigger, before determine_BCH() selects the
  // actual broadcast-channel slot.
  slot_num_ = (slot_count_ + 1) % m_frame_len;

  global_psf = 0;
  collected_fi_ = new Frame_info(512);
  collected_fi_->sti = this->global_sti;
  received_fi_list_= NULL;

  node_state_ = NODE_INIT;
  slot_state_ = BEGINING;
  collision_count_ = 0;
  localmerge_collision_count_ = 0;
  request_fail_times = 0;
  waiting_frame_count = 0;
  frame_count_ = 0;

  m_perceptionQueue.clear ();
  Simulator::Cancel (m_perceptionCompletionEvent);
  m_perceptionExecuting = false;
  m_nextPerceptionSequence = 1;
  perception_request_count_ = 0;
  perception_accept_count_ = 0;
  perception_execute_count_ = 0;
  perception_interrupted_count_ = 0;
  perception_drop_queue_full_count_ = 0;
  perception_drop_timeout_count_ = 0;
  perception_total_wait_time_ = Seconds (0);
  perception_slot_num_ = -1;
  perception_slot_count_ = 0;
  perception_slot_valid_ = false;
  perception_two_hop_reuse_selection_count_ = 0;
  perception_invalid_one_hop_selection_count_ = 0;
  received_perception_fi_slot_count_ = 0;
  perception_idle_frame_count_ = 0;
  perception_resource_release_count_ = 0;
  
  this->enable=0;
  this->packet_sended = 0;
  this->packet_received =0;

  recv_fi_count_ = 0;
  send_fi_count_ = 0;

//  std::cout<<"Start time:" << Simulator::Now().GetMicroSeconds() << "ID: " << this->GetGlobalSti() << std::endl;
//NanoSeconds

  // Start all nodes immediately.  This field is read by both the FI receive
  // path and the slot state machine, so leaving it uninitialized makes node
  // startup depend on process memory layout.
  m_start_delay_frames = 0;
  //m_start_delay_frames = m_uniformRandomVariable->GetInteger(0,10);
  int starttime = 1;
  location_initialed_ = false;
  direction_initialed_ = false;
  //std::cout<<"Start time:" << m_start_delay_frames << " ID: " << this->GetGlobalSti() << std::endl;
  Simulator::Schedule (MilliSeconds (starttime),&TdmaSatmac::slotHandler, this);
  //slotHandler();

  m_slot_group = -1;
  slot_group_length = 4;
  total_slot_group_count = 0;
  slot_group_count = 0;//当前时隙组index
  slotGroupWindowGeneration = 0;
  isNeedSg = 0;
  RefreshRunConfig ();
  isNeed_adj_Sg = 0;

 //TODO
 Simulator::Schedule ((MilliSeconds (starttime) * (slot_group_length +1)),&TdmaSatmac::slotgroupHandler, this);

}

void
TdmaSatmac::Initialize ()
{
  NS_LOG_FUNCTION_NOARGS ();
  g_initializeCallCount++;
  Start();
}

void
TdmaSatmac::SetSlotGroupConfig (bool enabled,
                                bool adjustEnabled,
                                double adjustRatioLow,
                                double adjustRatioHigh)
{
  m_hasExplicitSlotGroupConfig = true;
  slotgroup_ena = enabled;
  adj_ena_sg = adjustEnabled;
  adjRatio_low_sg = adjustRatioLow;
  adjRatio_high_sg = adjustRatioHigh;
}

void
TdmaSatmac::RefreshRunConfig ()
{
  g_refreshRunConfigCallCount++;
  if (m_hasExplicitSlotGroupConfig)
    {
      g_refreshRunConfigExplicitBypassCount++;
      return;
    }
  slotgroup_ena = RunNumber::GetInstance ().GetEnaSg ();
  adj_ena_sg = RunNumber::GetInstance ().GetAdjEnaSg ();
  adjRatio_low_sg = RunNumber::GetInstance ().GetAdjRatioLowSg ();
  adjRatio_high_sg = RunNumber::GetInstance ().GetAdjRatioHighSg ();
}

void
TdmaSatmac::ResetLocalFeedback ()
{
  Simulator::Cancel (m_localFeedbackEvent);
  m_localFeedbackWindows.clear ();
  m_localFeedbackMetrics = LocalFeedbackMetrics ();
  ResetExpansionFeedback ();
  ResetShrinkFeedback ();
  m_nextCommunicationWindow = Simulator::Now ().GetNanoSeconds () / 1000000000LL;
  m_nextPerceptionWindow = m_nextCommunicationWindow;
  // 跨过边界一个仿真时间步，保证边界处的完成事件已执行。
  m_localFeedbackEvent = Simulator::Schedule (
    Seconds (m_nextCommunicationWindow + 1) + TimeStep (1) - Simulator::Now (),
    &TdmaSatmac::UpdateLocalFeedback, this);
}

void
TdmaSatmac::RecordPeriodicAccessDelay (Time delay)
{
  if (delay.IsNegative ())
    return;
  auto& window = m_localFeedbackWindows[Simulator::Now ().GetNanoSeconds () / 1000000000LL];
  ++window.communicationSamples;
  window.communicationDelaySum += delay;
}

void
TdmaSatmac::RecordPerceptionGenerated (Time generatedAt)
{
  auto& window = m_localFeedbackWindows[generatedAt.GetNanoSeconds () / 1000000000LL];
  ++window.perceptionGenerated;
  window.latestDeadline = std::max (window.latestDeadline, generatedAt + m_perceptionMaxDelay);
}

void
TdmaSatmac::RecordPerceptionCompleted (Time generatedAt)
{
  const int64_t index = generatedAt.GetNanoSeconds () / 1000000000LL;
  auto it = m_localFeedbackWindows.find (index);
  // 只给已登记的同一产生窗口计数；调用方已检查按时完成。
  NS_ASSERT (index >= m_nextPerceptionWindow && it != m_localFeedbackWindows.end ());
  ++it->second.perceptionCompleted;
}

TdmaSatmac::LocalFeedbackMetrics
TdmaSatmac::GetLocalFeedbackMetrics () const
{
  return m_localFeedbackMetrics;
}

void
TdmaSatmac::ResetExpansionFeedback ()
{
  m_feedbackExpandStreak = 0;
  m_feedbackExpandPending = false;
}

void
TdmaSatmac::EvaluateExpansionFeedback (const LocalFeedbackWindow& window)
{
  // 实验阈值：成功率<80%、平均接入时延<40ms，连续两个1秒窗口。
  constexpr double successLow = 0.8;
  const Time delayLimit = MilliSeconds (40);
  constexpr uint32_t requiredWindows = 2;
  const bool valid = window.communicationSamples > 0 && window.perceptionGenerated > 0;
  const double success = window.perceptionGenerated == 0 ? 0.0 :
    static_cast<double> (window.perceptionCompleted) / window.perceptionGenerated;
  const Time delay = window.communicationSamples == 0 ? Seconds (0) :
    NanoSeconds (window.communicationDelaySum.GetNanoSeconds () / window.communicationSamples);
  //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " feedback success=" << success << " samples=" << window.perceptionGenerated << " commUs=" << delay.GetMicroSeconds() << " streakBefore=" << m_feedbackExpandStreak << std::endl;
  if (!valid || success >= successLow || delay >= delayLimit)
    {
      ResetExpansionFeedback ();
      return;
    }
  if (m_feedbackExpandStreak < requiredWindows)
    ++m_feedbackExpandStreak;
  m_feedbackExpandPending = m_feedbackExpandStreak >= requiredWindows;
}

void
TdmaSatmac::ResetShrinkFeedback ()
{
  m_feedbackShrinkStreak = 0;
  m_feedbackShrinkPending = false;
}

void
TdmaSatmac::EvaluateShrinkFeedback (const LocalFeedbackWindow& window)
{
  // 仅评价已成熟的通信窗口；无样本或平均值不超过70ms即中断连续计数。
  const Time delayLimit = MilliSeconds (70);
  constexpr uint32_t requiredWindows = 2;
  if (window.communicationSamples == 0 ||
      window.communicationDelaySum <= delayLimit * window.communicationSamples)
    {
      ResetShrinkFeedback ();
      return;
    }
  if (m_feedbackShrinkStreak < requiredWindows)
    ++m_feedbackShrinkStreak;
  m_feedbackShrinkPending = m_feedbackShrinkStreak >= requiredWindows;
}

void
TdmaSatmac::UpdateLocalFeedback ()
{
  const Time now = Simulator::Now ();
  while (Seconds (m_nextCommunicationWindow + 1) < now)
    {
      const auto& window = m_localFeedbackWindows[m_nextCommunicationWindow];
      m_localFeedbackMetrics.communicationWindowStart = Seconds (m_nextCommunicationWindow);
      m_localFeedbackMetrics.communicationSamples = window.communicationSamples;
      m_localFeedbackMetrics.communicationValid = window.communicationSamples != 0;
      m_localFeedbackMetrics.communicationAccessDelay = window.communicationSamples == 0
        ? Seconds (0) : NanoSeconds (window.communicationDelaySum.GetNanoSeconds () /
                                     window.communicationSamples);
      EvaluateShrinkFeedback (window);
      ++m_nextCommunicationWindow;
    }
  while (Seconds (m_nextPerceptionWindow + 1) + m_perceptionMaxDelay < now)
    {
      const auto& window = m_localFeedbackWindows[m_nextPerceptionWindow];
      if (window.latestDeadline >= now)
        break;
      m_localFeedbackMetrics.perceptionWindowStart = Seconds (m_nextPerceptionWindow);
      m_localFeedbackMetrics.perceptionGenerated = window.perceptionGenerated;
      m_localFeedbackMetrics.perceptionCompleted = window.perceptionCompleted;
      m_localFeedbackMetrics.perceptionValid = window.perceptionGenerated != 0;
      m_localFeedbackMetrics.perceptionSuccessRate = window.perceptionGenerated == 0
        ? 0.0 : static_cast<double> (window.perceptionCompleted) / window.perceptionGenerated;
      // 两项使用同一个窗口；每个窗口只评价一次，不混用最近的不同窗口结果。
      EvaluateExpansionFeedback (window);
      ++m_nextPerceptionWindow;
    }
  const int64_t firstNeeded = std::min (m_nextCommunicationWindow, m_nextPerceptionWindow);
  m_localFeedbackWindows.erase (m_localFeedbackWindows.begin (),
                               m_localFeedbackWindows.lower_bound (firstNeeded));
  m_localFeedbackEvent = Simulator::Schedule (Seconds (1),
                                            &TdmaSatmac::UpdateLocalFeedback, this);
}

bool
TdmaSatmac::RequestPerception (uint32_t requiredSlots)   //感知需求入队
{
  ++perception_request_count_;

  // 只接受固定组策略支持的三种长度。
  if (requiredSlots != 1 && requiredSlots != 5 && requiredSlots != 10)
    {
      NS_LOG_WARN ("Perception requires " << requiredSlots
                   << " slots; supported lengths are 1, 5 and 10");
      return false;
    }

  RecordPerceptionGenerated (Simulator::Now ());
  CleanupExpiredPerceptionRequests ();

  if (m_perceptionQueue.size () >= m_perceptionQueueLimit)
    {
      ++perception_drop_queue_full_count_;
      NS_LOG_INFO ("Node " << global_sti
                   << " drops new perception request because queue is full at "
                   << Simulator::Now ().GetMilliSeconds () << " ms");
      return false;
    }

  m_perceptionQueue.push_back (PerceptionRequest (m_nextPerceptionSequence++,
                                                  Simulator::Now (), requiredSlots));
  ++perception_accept_count_;
  perception_idle_frame_count_ = 0;

  NS_LOG_INFO ("Node " << global_sti
               << " perception request at "
               << Simulator::Now ().GetMilliSeconds () << " ms");

  return true;
}

bool
TdmaSatmac::IsPerceptionExecuting (void) const
{
  return m_perceptionExecuting;
}

uint32_t
TdmaSatmac::GetPerceptionRequestCount (void) const
{
  return perception_request_count_;
}

uint32_t
TdmaSatmac::GetPerceptionAcceptCount (void) const
{
  return perception_accept_count_;
}

uint32_t
TdmaSatmac::GetPerceptionExecuteCount (void) const
{
  return perception_execute_count_;
}

uint32_t
TdmaSatmac::GetPerceptionDropQueueFullCount (void) const
{
  return perception_drop_queue_full_count_;
}

uint32_t
TdmaSatmac::GetPerceptionDropTimeoutCount (void) const
{
  return perception_drop_timeout_count_;
}

uint32_t
TdmaSatmac::GetPerceptionQueueDepth (void) const
{
  return m_perceptionQueue.size ();
}

Time
TdmaSatmac::GetPerceptionTotalWaitTime (void) const
{
  return perception_total_wait_time_;
}

uint32_t
TdmaSatmac::GetPerceptionResourceHoldFrames (void) const
{
  return perception_resource_hold_frames_;
}

uint32_t
TdmaSatmac::GetPerceptionIdleFrameCount (void) const
{
  return perception_idle_frame_count_;
}

uint32_t
TdmaSatmac::GetPerceptionResourceReleaseCount (void) const
{
  return perception_resource_release_count_;
}

int
TdmaSatmac::GetCommunicationSlotNum (void) const
{
  return slot_num_;
}

int
TdmaSatmac::GetPerceptionSlotNum (void) const
{
  return perception_slot_num_;
}

bool
TdmaSatmac::IsPerceptionSlotValid (void) const
{
  return perception_slot_valid_;
}

void
TdmaSatmac::SetPerceptionTwoHopReuseEnabled (bool enabled)
{
  perception_two_hop_reuse_enabled_ = enabled;
}

bool
TdmaSatmac::GetPerceptionTwoHopReuseEnabled (void) const
{
  return perception_two_hop_reuse_enabled_;
}

uint32_t
TdmaSatmac::GetPerceptionTwoHopReuseSelectionCount (void) const
{
  return perception_two_hop_reuse_selection_count_;
}

uint32_t
TdmaSatmac::GetPerceptionInvalidOneHopSelectionCount (void) const
{
  return perception_invalid_one_hop_selection_count_;
}

int
TdmaSatmac::GetSlotResourceDemandType (int slot) const
{
  if (slot < 0 || slot >= m_frame_len ||
      collected_fi_ == 0 ||
      collected_fi_->slot_describe == 0)
    {
      return RESOURCE_DEMAND_NONE;
    }

  return collected_fi_->slot_describe[slot].resource_demand_type;
}

uint32_t
TdmaSatmac::GetReceivedPerceptionFiSlotCount (void) const
{
  return received_perception_fi_slot_count_;
}

uint32_t
TdmaSatmac::GetKnownPerceptionSlotCount (void) const
{
  if (collected_fi_ == 0 || collected_fi_->slot_describe == 0)
    {
      return 0;
    }

  uint32_t count = 0;
  for (int i = 0; i < m_frame_len; ++i)
    {
      if (collected_fi_->slot_describe[i].resource_demand_type ==
          RESOURCE_DEMAND_PERCEPTION)
        {
          ++count;
        }
    }
  return count;
}

std::string
TdmaSatmac::GetKnownPerceptionSlotSummary (void) const
{
  if (collected_fi_ == 0 || collected_fi_->slot_describe == 0)
    {
      return "none";
    }

  std::ostringstream oss;
  bool first = true;
  for (int i = 0; i < m_frame_len; ++i)
    {
      const slot_tag& tag = collected_fi_->slot_describe[i];
      if (tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION)
        {
          continue;
        }

      if (!first)
        {
          oss << ",";
        }
      first = false;

      oss << "slot" << i << ":";
      if (IsLocalPerceptionResourceSlot (i))
        {
          oss << "mine:sti" << global_sti;
          continue;
        }

      switch (tag.busy)
        {
        case SLOT_FREE:
          oss << "free";
          break;
        case SLOT_1HOP:
          oss << "1hop";
          break;
        case SLOT_2HOP:
          oss << "2hop";
          break;
        case SLOT_COLLISION:
          oss << "collision";
          break;
        default:
          oss << "busy" << static_cast<int> (tag.busy);
          break;
        }

      oss << ":sti" << tag.sti;
    }

  return first ? "none" : oss.str ();
}

void
TdmaSatmac::SetPerceptionReadCallback (Callback<void, int, Time> cb)
{
  m_perceptionReadCallback = cb;
}

void
TdmaSatmac::CleanupExpiredPerceptionRequests (void)
{
  Time now = Simulator::Now ();

  while (!m_perceptionQueue.empty ())
    {
      const PerceptionRequest& request = m_perceptionQueue.front ();
      // 恰好在截止时刻完成也合法；连立即开始都来不及的任务提前丢弃。
      if (now + GetSlotTime () * request.requiredSlots <=
          request.requestTime + m_perceptionMaxDelay)
        {
          break;
        }

      //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " expire born=" << request.requestTime.GetMicroSeconds() << " slot=" << perception_slot_num_ << " frame=" << m_frame_len << std::endl;
      ++perception_drop_timeout_count_;
      m_perceptionQueue.pop_front ();
    }
}

bool
TdmaSatmac::HasPendingPerceptionRequest (void)
{
  CleanupExpiredPerceptionRequests ();
  return m_perceptionExecuting || !m_perceptionQueue.empty ();
}

void
TdmaSatmac::ReadPerceptionData (void)
{
  if (!m_perceptionReadCallback.IsNull ())
    {
      m_perceptionReadCallback (global_sti, Simulator::Now ());
    }
}

bool
TdmaSatmac::ExecutePendingPerceptionRequest (void) //感知需求出队
{
  CleanupExpiredPerceptionRequests ();
  if (m_perceptionResourceState != PerceptionResourceState::RESERVED ||
      m_perceptionExecuting || m_perceptionQueue.empty ())
    {
      return false;
    }

  // 检查通过才出队；长度不匹配时等待分配更新。
  if ((node_state_ != NODE_WORK_FI && node_state_ != NODE_WORK_ADJ) ||
      slot_num_ < 0 || slot_num_ >= m_frame_len ||
      slot_count_ != perception_slot_num_ || !IsLocalPerceptionResourceValid () ||
      perception_slot_count_ != m_perceptionQueue.front ().requiredSlots)
    {
      return false;
    }
  PerceptionRequest request = m_perceptionQueue.front ();
  m_perceptionQueue.pop_front ();
  m_activePerceptionRequest = request;
  m_activePerceptionStartSlot = perception_slot_num_;
  m_activePerceptionFrameLength = m_frame_len;
  m_activePerceptionWait = Simulator::Now () - request.requestTime;
  m_perceptionExecuting = true;
  perception_idle_frame_count_ = 0;
  m_perceptionCompletionEvent = Simulator::Schedule (
      GetSlotTime () * request.requiredSlots,
      &TdmaSatmac::CompletePerceptionRequest, this);
  // 保持原回调在感知槽起点读取的语义；读取回调不再代表任务完成。
  ReadPerceptionData ();
  return true;
}

bool
TdmaSatmac::IsActivePerceptionResourceValid () const
{
  return m_perceptionResourceState == PerceptionResourceState::RESERVED &&
         (node_state_ == NODE_WORK_FI || node_state_ == NODE_WORK_ADJ) &&
         slot_num_ >= 0 && slot_num_ < m_frame_len &&
         m_frame_len == m_activePerceptionFrameLength &&
         perception_slot_num_ == m_activePerceptionStartSlot &&
         perception_slot_count_ == m_activePerceptionRequest.requiredSlots &&
         IsLocalPerceptionResourceValid ();
}

void
TdmaSatmac::InterruptPerceptionRequest ()
{
  if (!m_perceptionExecuting)
    {
      return;
    }
  Simulator::Cancel (m_perceptionCompletionEvent);
  m_perceptionExecuting = false;
  ++perception_interrupted_count_;
}

void
TdmaSatmac::CompletePerceptionRequest (void)
{
  if (!m_perceptionExecuting)
    {
      return;
    }
  if (!IsActivePerceptionResourceValid ())
    {
      InterruptPerceptionRequest ();
      return;
    }
  m_perceptionExecuting = false;
  if (Simulator::Now () <= m_activePerceptionRequest.requestTime + m_perceptionMaxDelay)
    {
      RecordPerceptionCompleted (m_activePerceptionRequest.requestTime);
      ++perception_execute_count_; //兼容旧接口：现在仅计按时完成的任务
      perception_total_wait_time_ += m_activePerceptionWait;
    }
  else
    {
      ++perception_drop_timeout_count_;
    }
}

// 仅建立候选：由adjFrameLen在满足缩帧整理条件且本次未改变帧长时调用。
bool
TdmaSatmac::BeginPerceptionMove ()
{
  if (m_perceptionMoveStartSlot >= 0 || node_state_ != NODE_WORK_FI ||
      !adj_frame_ena_ || m_frame_len <= adj_frame_lower_bound_ ||
      m_perceptionResourceState != PerceptionResourceState::RESERVED ||
      !IsLocalPerceptionResourceValid () ||
      perception_slot_num_ + perception_slot_count_ <= static_cast<uint32_t> (m_frame_len / 2))
    return false;
  const int candidate = SelectFrontHalfPerceptionBlock (perception_slot_count_);
  // 本阶段只处理不重叠迁移，清理新候选绝不能触碰正在服务的旧块。
  if (candidate < 0 || candidate + static_cast<int> (perception_slot_count_) > perception_slot_num_)
    return false;
  m_perceptionMoveStartSlot = candidate;
  m_perceptionMoveSlotCount = perception_slot_count_;
  m_perceptionMoveFrame = m_frame_len;
  return true;
}

bool
TdmaSatmac::IsPerceptionMoveValid () const
{
  if (m_perceptionMoveStartSlot < 0 || m_perceptionMoveFrame != m_frame_len ||
      m_perceptionResourceState != PerceptionResourceState::RESERVED ||
      node_state_ != NODE_WORK_FI || !IsLocalPerceptionResourceValid () ||
      m_perceptionMoveSlotCount != perception_slot_count_ ||
      m_perceptionMoveStartSlot + m_perceptionMoveSlotCount >
          static_cast<uint32_t> (m_frame_len / 2) ||
      !IsPerceptionBlockAvailable (m_perceptionMoveStartSlot, m_perceptionMoveSlotCount))
    return false;
  if (m_perceptionMovePrepared)
    for (uint32_t i = 0; i < m_perceptionMoveSlotCount; ++i)
      {
        const auto& tag = collected_fi_->slot_describe[m_perceptionMoveStartSlot + i];
        if (tag.sti != global_sti || tag.busy != SLOT_1HOP ||
            tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION)
          return false;
      }
  return true;
}

void
TdmaSatmac::ClearPerceptionMove ()
{
  if (m_perceptionMoveStartSlot < 0)
    return;
  if (m_perceptionMovePrepared && collected_fi_ && collected_fi_->slot_describe)
    for (uint32_t i = 0; i < m_perceptionMoveSlotCount; ++i)
      {
        const int slot = m_perceptionMoveStartSlot + i;
        if (slot >= collected_fi_->frame_len) break;
        auto& tag = collected_fi_->slot_describe[slot];
        if (tag.sti != global_sti || tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION)
          continue;
        if (tag.busy == SLOT_COLLISION)
          tag.sti = 0; // 保留冲突老化，不覆盖邻居的新声明。
        else
          tag = slot_tag ();
      }
  m_perceptionMoveStartSlot = -1;
  m_perceptionMoveSlotCount = 0;
  m_perceptionMoveFrame = 0;
  m_perceptionMovePrepared = false;
  m_perceptionMoveAdvertised = false;
  m_perceptionMoveAdvertisedAt = Seconds (0);
  ++m_perceptionGeneration; // 禁止延迟FI重新声明已撤销的候选。
}

void
TdmaSatmac::PreparePerceptionMove ()
{
  if (m_perceptionMoveStartSlot < 0) return;
  if (!IsPerceptionMoveValid ())
    {
      ClearPerceptionMove ();
      return;
    }
  if (m_perceptionMovePrepared) return;
  for (uint32_t i = 0; i < m_perceptionMoveSlotCount; ++i)
    {
      auto& tag = collected_fi_->slot_describe[m_perceptionMoveStartSlot + i];
      tag = slot_tag ();
      tag.sti = global_sti;
      tag.busy = SLOT_1HOP;
      tag.resource_demand_type = RESOURCE_DEMAND_PERCEPTION;
      tag.count_2hop = tag.count_3hop = 1;
      tag.life_time = slot_lifetime_frame_;
      tag.existed = 1;
    }
  m_perceptionMovePrepared = true;
  ++m_perceptionGeneration;
}

// 仅在自己的BS合并FI之后调用：新块申请成立后再切换，旧块不中途停用。
void
TdmaSatmac::CheckPerceptionMoveAdmission ()
{
  if (m_perceptionMoveStartSlot < 0) return;
  if (!IsPerceptionMoveValid ())
    {
      ClearPerceptionMove ();
      return;
    }
  if (!m_perceptionMovePrepared || !m_perceptionMoveAdvertised ||
      Simulator::Now ().GetTimeStep () / GetSlotTime ().GetTimeStep () <=
          m_perceptionMoveAdvertisedAt.GetTimeStep () / GetSlotTime ().GetTimeStep () ||
      m_perceptionExecuting)
    return;

  // 有任务执行时留到后续BS重查；这里旧块、新块均已逐槽验证有效。
  // 只释放自己的旧声明，保留新块的本地表记录。
  for (uint32_t i = 0; i < perception_slot_count_; ++i)
    {
      auto& tag = collected_fi_->slot_describe[perception_slot_num_ + i];
      if (tag.sti == global_sti && tag.busy == SLOT_1HOP &&
          tag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION)
        tag = slot_tag ();
    }
  perception_slot_num_ = m_perceptionMoveStartSlot;
  perception_slot_count_ = m_perceptionMoveSlotCount;
  m_perceptionRequestFrame = m_frame_len;
  m_perceptionAdvertised = true;
  m_perceptionAdvertisedAt = m_perceptionMoveAdvertisedAt;
  perception_idle_frame_count_ = 0;
  // 新块已经成为服务块，清理迁移记录时不能再清除它的时隙表记录。
  m_perceptionMovePrepared = false;
  ClearPerceptionMove (); // 同时更新版本，阻止旧FI重新声明已释放的旧块。
}

bool//判断某个槽是否属于本节点保留的资源块
TdmaSatmac::IsLocalPerceptionResourceSlot (int slot) const
{
  if (m_perceptionMovePrepared && slot >= m_perceptionMoveStartSlot &&
      static_cast<uint32_t> (slot - m_perceptionMoveStartSlot) < m_perceptionMoveSlotCount)
    return true;
  return m_perceptionClaimPrepared && perception_slot_valid_ && perception_slot_num_ >= 0 &&
         slot >= perception_slot_num_ &&
         static_cast<uint32_t> (slot - perception_slot_num_) < perception_slot_count_;
}

bool
TdmaSatmac::IsLocalPerceptionResourceValid (void) const
{
  if (!m_perceptionClaimPrepared || !perception_slot_valid_ ||
      !IsPerceptionBlockAvailable (perception_slot_num_, perception_slot_count_))
    {
      return false;
    }
  for (uint32_t offset = 0; offset < perception_slot_count_; ++offset)
    {
      const slot_tag& tag = collected_fi_->slot_describe[perception_slot_num_ + offset];
      if (tag.sti != global_sti || tag.busy != SLOT_1HOP ||
          tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION)
        {
          return false;
        }
    }
  return true;
}

void
TdmaSatmac::ClearLocalPerceptionResourceMark (void)
{
  ClearPerceptionMove ();
  const bool hadClaim = m_perceptionClaimPrepared;
  m_perceptionResourceState = PerceptionResourceState::NONE;
  m_perceptionAdvertised = false;
  m_perceptionClaimPrepared = false;
  ++m_perceptionGeneration;
  if (!hadClaim || perception_slot_num_ < 0 || collected_fi_ == nullptr ||
      collected_fi_->slot_describe == nullptr)
    {
      return;
    }
  // 按旧分配范围清理，包括缩帧后落在新帧外、但仍位于表容量内的槽。
  for (int slot = perception_slot_num_; slot < collected_fi_->frame_len &&
       static_cast<uint32_t> (slot - perception_slot_num_) < perception_slot_count_; ++slot)
    {
      slot_tag& tag = collected_fi_->slot_describe[slot];
      if (tag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION &&
          tag.sti == global_sti && tag.busy == SLOT_COLLISION)
        {
          // 已放弃的冲突槽不再声称自己是所有者；保留冲突及其老化期限。
          tag.sti = 0;
          continue;
        }
      if (tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION ||
          tag.busy == SLOT_COLLISION || tag.locker)
        {
          continue;
        }
      if (tag.sti == global_sti)
        {
          tag = slot_tag ();
        }
      else if (tag.sti == 0 && tag.busy == SLOT_FREE)
        {
          // 本地保留沿用FREE+感知类型标记；邻居记录不可清除。
          tag.resource_demand_type = RESOURCE_DEMAND_NONE;
        }
    }
}

void
TdmaSatmac::MarkLocalCommunicationResourceSlot (void)
{
  if (slot_num_ < 0 ||
      slot_num_ >= m_frame_len ||
      collected_fi_ == 0 ||
      collected_fi_->slot_describe == 0)
    {
      return;
    }

  slot_tag& tag = collected_fi_->slot_describe[slot_num_];
  if (tag.sti == global_sti && tag.busy != SLOT_FREE)
    {
      tag.resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;
    }
}

void
TdmaSatmac::MarkLocalPerceptionResourceSlot (void)
{
  if (!m_perceptionClaimPrepared)
    {
      return; //仅保存候选时，不能在每槽更新中提前写入占用
    }
  // 整段预检通过才写入，不能只标记可用的半段资源。
  if (!perception_slot_valid_ ||
      !IsPerceptionBlockAvailable (perception_slot_num_, perception_slot_count_))
    {
      return;
    }
  for (uint32_t offset = 0; offset < perception_slot_count_; ++offset)
    {
      slot_tag& tag = collected_fi_->slot_describe[perception_slot_num_ + offset];
      // 已有自身占用不重置，保留合并得到的计数和状态。
      if (tag.sti == global_sti && tag.busy == SLOT_1HOP &&
          tag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION)
        {
          continue;
        }
      tag = slot_tag ();
      tag.busy = SLOT_1HOP;
      tag.sti = global_sti;
      tag.count_2hop = 1;
      tag.count_3hop = 1;
      tag.life_time = slot_lifetime_frame_;
      tag.existed = 1;
      tag.resource_demand_type = RESOURCE_DEMAND_PERCEPTION;
    }
}

void
TdmaSatmac::ApplyReceivedResourceDemandType (slot_tag& localTag,
                                             const slot_tag& recvTag) const
{
  if (localTag.busy == SLOT_FREE)
    {
      localTag.resource_demand_type = RESOURCE_DEMAND_NONE;
      return;
    }

  if (recvTag.resource_demand_type != RESOURCE_DEMAND_NONE)
    {
      localTag.resource_demand_type = recvTag.resource_demand_type;
      return;
    }

  if (localTag.resource_demand_type == RESOURCE_DEMAND_NONE)
    {
      localTag.resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;
    }
}

bool
TdmaSatmac::IsReusableTwoHopPerceptionSlot (int slot) const
{
  if (!perception_two_hop_reuse_enabled_ ||
      slot < 0 || slot >= m_frame_len ||
      slot == slot_num_ || slot == slot_adj_candidate_ ||
      collected_fi_ == 0 || collected_fi_->slot_describe == 0)
    {
      return false;
    }

  const slot_tag& tag = collected_fi_->slot_describe[slot];
  return tag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION &&
         tag.busy == SLOT_2HOP &&
         tag.sti != global_sti &&
         !tag.locker;
}

bool
TdmaSatmac::IsSlotAvailableForLocalPerception (int slot) const
{
  if (slot < 0 || slot >= m_frame_len)
    {
      return false;
    }

  if (slot == slot_num_ || slot == slot_adj_candidate_)
    {
      return false;
    }

  if (collected_fi_ == 0 || collected_fi_->slot_describe == 0 ||
      slot >= collected_fi_->frame_len)
    {
      return false;
    }

  const slot_tag& tag = collected_fi_->slot_describe[slot];
  if (tag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION)
    {
      if (!perception_two_hop_reuse_enabled_)
        {
          // Strict mode: preserve the original behavior.  A perception slot
          // learned from any other node is not reusable.
          return IsLocalPerceptionResourceSlot (slot) &&
                 (tag.sti == global_sti && tag.busy == SLOT_1HOP) &&
                 !tag.locker;
        }

      if (tag.locker || tag.busy == SLOT_COLLISION)
        {
          return false;
        }

      // Reuse mode only relaxes perception-to-perception avoidance.  A
      // two-hop perception resource may be spatially reused, while a direct
      // neighbor's (SLOT_1HOP) perception resource remains protected.
      if (IsReusableTwoHopPerceptionSlot (slot))
        {
          return true;
        }

      return IsLocalPerceptionResourceSlot (slot) &&
             (tag.sti == global_sti && tag.busy == SLOT_1HOP);
    }

  if (tag.busy != SLOT_FREE || tag.locker)
    {
      return false;
    }

  return true;
}

int
TdmaSatmac::GetPerceptionGroupCount (void) const
{
  return m_frame_len > 0 ? m_frame_len / PERCEPTION_GROUP_SIZE : 0;
}

int
TdmaSatmac::GetPerceptionGroupStartSlot (int group) const
{
  if (group < 0 || group >= GetPerceptionGroupCount ())
    {
      return -1;
    }
  return group * PERCEPTION_GROUP_SIZE;
}

int
TdmaSatmac::GetPerceptionTailStartSlot (void) const
{
  // 计算帧尾零散槽的起点
  return GetPerceptionGroupCount () * PERCEPTION_GROUP_SIZE;
}

TdmaSatmac::PerceptionGroupState
TdmaSatmac::GetPerceptionGroupState (int group) const
{
  const int start = GetPerceptionGroupStartSlot (group);
  if (start < 0 || collected_fi_ == nullptr ||
      collected_fi_->slot_describe == nullptr ||
      start + PERCEPTION_GROUP_SIZE > collected_fi_->frame_len)
    {
      return PerceptionGroupState::UNAVAILABLE;
    }

  int available = 0;
  for (int slot = start; slot < start + PERCEPTION_GROUP_SIZE; ++slot)
    {
      // 沿用当前感知安全检查，区分邻居占用和自身合法保留的资源。
      if (IsSlotAvailableForLocalPerception (slot))
        {
          ++available;
        }
    }
  if (available == PERCEPTION_GROUP_SIZE)
    {
      return PerceptionGroupState::FULL;
    }
  return available > 0 ? PerceptionGroupState::PARTIAL
                       : PerceptionGroupState::UNAVAILABLE;
}

bool
TdmaSatmac::AreAdjacentPerceptionGroupsAvailable (int firstGroup) const
{
  // 先检查边界，不允许最后一组跨帧连接，也不把帧尾算作完整组。
  if (firstGroup < 0 || firstGroup >= GetPerceptionGroupCount () - 1)
    {
      return false;
    }
  return GetPerceptionGroupState (firstGroup) == PerceptionGroupState::FULL &&
         GetPerceptionGroupState (firstGroup + 1) == PerceptionGroupState::FULL;
}

bool
TdmaSatmac::IsPerceptionBlockAvailable (int start, uint32_t requiredSlots) const
{
  // 检查整段边界与逐槽可用性，不允许跨帧拼接。
  if ((requiredSlots != 1 && requiredSlots != 5 && requiredSlots != 10) ||
      start < 0 || start >= m_frame_len ||
      requiredSlots > static_cast<uint32_t> (m_frame_len - start) ||
      collected_fi_ == nullptr || collected_fi_->slot_describe == nullptr ||
      start + static_cast<int> (requiredSlots) > collected_fi_->frame_len)
    {
      return false;
    }
  for (uint32_t offset = 0; offset < requiredSlots; ++offset)
    {
      if (!IsSlotAvailableForLocalPerception (start + offset))
        {
          return false;
        }
    }
  return true;
}

int
TdmaSatmac::SelectFixedGroupPerceptionBlock (uint32_t requiredSlots) const
{
  return SelectFixedGroupPerceptionBlockInRange (requiredSlots, m_frame_len);
}

int
TdmaSatmac::SelectFrontHalfPerceptionBlock (uint32_t requiredSlots) const
{
  return SelectFixedGroupPerceptionBlockInRange (requiredSlots, m_frame_len / 2);
}

int
TdmaSatmac::SelectFixedGroupPerceptionBlockInRange (uint32_t requiredSlots,
                                                   int endSlotExclusive) const
{
  // 只搜索[0, endSlotExclusive)，不修改FI、旧资源或申请状态。
  // 五槽组仍从槽0对齐；搜索范围尾部不足五槽的部分仅供1槽任务使用。
  if ((requiredSlots != 1 && requiredSlots != 5 && requiredSlots != 10) ||
      m_frame_len <= 0 || endSlotExclusive <= 0 || endSlotExclusive > m_frame_len ||
      requiredSlots > static_cast<uint32_t> (endSlotExclusive) || slot_num_ < 0 || slot_num_ >= m_frame_len)
    {
      return -1;
    }
  const int scanStart = (slot_num_ + m_frame_len / 2) % m_frame_len;
  const int groupCount = endSlotExclusive / PERCEPTION_GROUP_SIZE;
  std::vector<PerceptionGroupState> states;
  for (int group = 0; group < groupCount; ++group)
    {
      states.push_back (GetPerceptionGroupState (group));
    }
  if (requiredSlots == 1)
    {
      // 先尾部零散槽，再PARTIAL组；同级沿用本节点循环扫描起点。
      for (int tier = 0; tier < 2; ++tier)
        {
          for (int offset = 0; offset < m_frame_len; ++offset)
            {
              const int slot = (scanStart + offset) % m_frame_len;
              if (slot >= endSlotExclusive)
                continue;
              const bool tail = slot >= groupCount * PERCEPTION_GROUP_SIZE;
              const bool eligible = tier == 0 ? tail :
                (!tail && states[slot / PERCEPTION_GROUP_SIZE] ==
                            PerceptionGroupState::PARTIAL);
              if (eligible && IsPerceptionBlockAvailable (slot, 1))
                {
                  return slot;
                }
            }
        }
    }
  // FULL连续段中取最短够用段的边缘；孤立组自然优先供5槽使用。
  const int neededGroups = requiredSlots == 10 ? 2 : 1;
  int best = -1;
  int bestRun = groupCount + 1;
  int bestDistance = m_frame_len;
  for (int group = 0; group < groupCount;)
    {
      if (states[group] != PerceptionGroupState::FULL)
        {
          ++group;
          continue;
        }
      const int first = group;
      while (group < groupCount && states[group] == PerceptionGroupState::FULL)
        {
          ++group;
        }
      const int run = group - first;
      if (run < neededGroups)
        {
          continue;
        }
      const int left = first * PERCEPTION_GROUP_SIZE;
      const int right = group * PERCEPTION_GROUP_SIZE - requiredSlots;
      for (int candidate : {left, right})
        {
          const int distance = (candidate - scanStart + m_frame_len) % m_frame_len;
          if (IsPerceptionBlockAvailable (candidate, requiredSlots) &&
              (run < bestRun || (run == bestRun && distance < bestDistance)))
            {
              best = candidate;
              bestRun = run;
              bestDistance = distance;
            }
        }
    }
  return best;
}

bool
TdmaSatmac::IsSlotFreeForSlotGroup (int slot) const
{
  if (slot < 0 || slot >= m_frame_len ||
      collected_fi_ == 0 ||
      collected_fi_->slot_describe == 0)
    {
      return false;
    }

  const slot_tag& tag = collected_fi_->slot_describe[slot];
  return tag.busy == SLOT_FREE &&
         tag.resource_demand_type != RESOURCE_DEMAND_PERCEPTION &&
         !tag.locker;
}

int
TdmaSatmac::GetSlotGroupMaxConsecutiveFreeSlots (int slotGroup,
                                                  int unavailableSlot) const
{
  if (slot_group_length <= 0 || slotGroup < 0 ||
      slotGroup >= m_frame_len / slot_group_length)
    {
      return 0;
    }

  const int firstSlot = slotGroup * slot_group_length;
  const int lastSlot = std::min (firstSlot + slot_group_length, m_frame_len);
  int currentConsecutiveFree = 0;
  int maxConsecutiveFree = 0;

  for (int slot = firstSlot; slot < lastSlot; ++slot)
    {
      // unavailableSlot is treated as occupied so callers can evaluate the
      // slot-group fragmentation that would result from choosing a candidate.
      if (slot != unavailableSlot && IsSlotFreeForSlotGroup (slot))
        {
          ++currentConsecutiveFree;
          maxConsecutiveFree = std::max (maxConsecutiveFree,
                                         currentConsecutiveFree);
        }
      else
        {
          currentConsecutiveFree = 0;
        }
    }

  return maxConsecutiveFree;
}

int
TdmaSatmac::DeterminePerceptionResourceSlot (void)
{
  if (m_frame_len <= 1 || slot_group_length <= 0 ||
      slot_num_ < 0 || slot_num_ >= m_frame_len)
    {
      return -1;
    }

  const int start = (slot_num_ + m_frame_len / 2) % m_frame_len;

  // When reuse is enabled, first try to consolidate perception resources by
  // selecting a known two-hop perception slot.  This keeps more completely
  // free slots available for the slot-group CSMA mechanism.
  if (perception_two_hop_reuse_enabled_)
    {
      for (int offset = 0; offset < m_frame_len; ++offset)
        {
          const int candidate = (start + offset) % m_frame_len;
          if (IsReusableTwoHopPerceptionSlot (candidate))
            {
              return candidate;
            }
        }
    }

#if 0
  // 【对照实验保留：旧的“首个可用感知时隙”选择逻辑】
  //
  // 这段代码是碎片感知选择改进之前的普通空闲时隙选择方式：
  // 从 start 开始循环扫描，找到第一个本地可用时隙后立即返回，
  // 不评估该选择是否会切碎 slot-group 的连续 CSMA 窗口。
  //
  // 当前使用下方最新的“保护连续 CSMA 窗口”评分逻辑，因此这里用
  // #if 0 暂时停用。需要恢复旧逻辑做对照实验时：
  //   1. 把上面的 #if 0 改成 #if 1；
  //   2. 重新编译 v2x_communication_example；
  //   3. 实验结束后改回 #if 0，恢复最新选择机制。
  //
  // 两跳感知复用逻辑位于这段代码之前，因此：
  //   - 正式示例保持 twoHopReuse=true 时，对应“仅两跳复用”实验；
  //   - 同时关闭 twoHopReuse 时，对应最早的原始选择实验。
  for (int offset = 0; offset < m_frame_len; ++offset)
    {
      const int candidate = (start + offset) % m_frame_len;
      if (IsSlotAvailableForLocalPerception (candidate))
        {
          return candidate;
        }
    }

  return -1;
#endif

  // Rank otherwise-free candidates by their effect on the four-slot CSMA
  // groups.  This naturally prefers an isolated free slot in an already
  // unusable group (zero loss), then an edge of a consecutive free run, and
  // only as a last resort a slot that destroys the group's final free pair.
  int selected = -1;
  bool selectedDestroysAvailableGroup = true;
  int selectedWindowCapacityLoss = m_frame_len + 1;
  bool selectedGroupIsActive = true;

  for (int offset = 0; offset < m_frame_len; ++offset)
    {
      const int candidate = (start + offset) % m_frame_len;
      if (!IsSlotAvailableForLocalPerception (candidate))
        {
          continue;
        }

      const int slotGroup = candidate / slot_group_length;
      const int beforeMax =
        GetSlotGroupMaxConsecutiveFreeSlots (slotGroup);
      const int afterMax =
        GetSlotGroupMaxConsecutiveFreeSlots (slotGroup, candidate);
      const bool destroysAvailableGroup = beforeMax >= 2 && afterMax < 2;

      // SlotGroupStart() keeps the medium in CSMA for maxFreeSlots - 1 slot
      // durations.  Compare that usable capacity before and after selection.
      const int beforeWindowCapacity = std::max (0, beforeMax - 1);
      const int afterWindowCapacity = std::max (0, afterMax - 1);
      const int windowCapacityLoss =
        beforeWindowCapacity - afterWindowCapacity;

      bool groupIsActive = false;
      if (slotGroup >= 0 &&
          static_cast<std::size_t> (slotGroup) < m_sg_info.size ())
        {
          const slot_group_info& groupInfo = m_sg_info[slotGroup];
          groupIsActive = groupInfo.t_valid > 0 &&
                          groupInfo.geohash != -1 &&
                          groupInfo.sg_busy != SLOT_GROUP_FREE;
        }

      const bool isBetter =
        selected < 0 ||
        destroysAvailableGroup < selectedDestroysAvailableGroup ||
        (destroysAvailableGroup == selectedDestroysAvailableGroup &&
         windowCapacityLoss < selectedWindowCapacityLoss) ||
        (destroysAvailableGroup == selectedDestroysAvailableGroup &&
         windowCapacityLoss == selectedWindowCapacityLoss &&
         groupIsActive < selectedGroupIsActive);

      if (isBetter)
        {
          selected = candidate;
          selectedDestroysAvailableGroup = destroysAvailableGroup;
          selectedWindowCapacityLoss = windowCapacityLoss;
          selectedGroupIsActive = groupIsActive;
        }
    }

  return selected;
}

//UpdateLocalPerceptionSlot：每个 slot 更新一次本节点的本地感知 slot。
//如果当前感知 slot 仍然可用，就保持不变；否则从本地 FI 表中重新选择一个空闲 slot。
void
TdmaSatmac::UpdateLocalPerceptionSlot (void)
{
  if (m_perceptionMoveStartSlot >= 0 && !IsPerceptionMoveValid ())
    ClearPerceptionMove ();
  // 在清理或重选前终止失效任务，避免旧完成事件误计成功。
  if (m_perceptionExecuting && !IsActivePerceptionResourceValid ())
    {
      InterruptPerceptionRequest ();
    }
  if ((node_state_ != NODE_WORK_FI && node_state_ != NODE_WORK_ADJ) ||
      m_frame_len <= 1 ||
      slot_num_ < 0 ||
      slot_num_ >= m_frame_len)
    {
      ClearLocalPerceptionResourceMark ();
		//节点刚开始时默认没有感知 slot
      perception_slot_num_ = -1;
      perception_slot_count_ = 0;
      perception_slot_valid_ = false;
      perception_idle_frame_count_ = 0;
      return;
    }

  MarkLocalCommunicationResourceSlot ();

  // 即使队列为空也要检查整段；避免保留已冲突或缩帧越界的资源。
  if (perception_slot_valid_ && !IsPerceptionAllocationValid ())
    {
      AbandonPerceptionClaim ();
    }

  RefreshPerceptionRequestFrame ();

  const bool hasPendingPerceptionRequest = HasPendingPerceptionRequest ();
  if (hasPendingPerceptionRequest)
    {
      perception_idle_frame_count_ = 0;
    }

  if (!hasPendingPerceptionRequest && !perception_slot_valid_)
    {
      ClearLocalPerceptionResourceMark ();
      return;
    }

  if (!hasPendingPerceptionRequest && perception_slot_valid_)
    {
      if (slot_count_ == 0 &&
          perception_idle_frame_count_ < perception_resource_hold_frames_)
        {
          ++perception_idle_frame_count_;
        }

      if (perception_idle_frame_count_ >= perception_resource_hold_frames_)
        {
          ClearLocalPerceptionResourceMark ();
          perception_slot_num_ = -1;
          perception_slot_count_ = 0;
          perception_slot_valid_ = false;
          perception_idle_frame_count_ = 0;
          ++perception_resource_release_count_;
          return;
        }

      MarkLocalPerceptionResourceSlot ();
      return;
    }

  // 执行中的任务已出队；不访问队首，也不为后续任务切换资源。
  if (m_perceptionExecuting)
    {
      MarkLocalPerceptionResourceSlot ();
      return;
    }

  // HasPendingPerceptionRequest()包含执行中状态，不能据此直接front()。
  if (m_perceptionQueue.empty ())
    {
      return;
    }
  const uint32_t requiredSlots = m_perceptionQueue.front ().requiredSlots;
  if (IsPerceptionAllocationValid () &&
      perception_slot_count_ == requiredSlots)
    {
      MarkLocalPerceptionResourceSlot ();
      return;
    }

  ClearLocalPerceptionResourceMark ();
  perception_slot_num_ = -1;
  perception_slot_count_ = 0;
  perception_slot_valid_ = false;

  if (Simulator::Now () < m_perceptionRetryAt)
    {
      return;
    }
  // 按固定五槽组选择；旧CSMA碎片评分函数保留，但不再从此入口调用。
  int selected = SelectFixedGroupPerceptionBlock (requiredSlots);
  if (selected < 0)
    {
      perception_slot_num_ = -1;
      perception_slot_count_ = 0;
      perception_slot_valid_ = false;
      return;
    }

  // Temporary validation counters.  They record the state that justified
  // the selection before MarkLocalPerceptionResourceSlot() changes anything.
  const slot_tag& selectedTag = collected_fi_->slot_describe[selected];
  if (selectedTag.resource_demand_type == RESOURCE_DEMAND_PERCEPTION &&
      selectedTag.sti != global_sti)
    {
      if (selectedTag.busy == SLOT_2HOP)
        {
          ++perception_two_hop_reuse_selection_count_;
        }
      else if (selectedTag.busy == SLOT_1HOP)
        {
          ++perception_invalid_one_hop_selection_count_;
        }
    }

  m_perceptionResourceState = PerceptionResourceState::REQUESTING;
  m_perceptionRequestFrame = m_frame_len;
  perception_slot_num_ = selected;
  perception_slot_count_ = requiredSlots;
  perception_slot_valid_ = true;
  //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " select slot=" << selected << " frame=" << m_frame_len << std::endl;
  // 候选只保存范围；自己的BS中复查通过后才写入FI表。
}

//判断当前 slot 是不是本节点的感知 slot
bool
TdmaSatmac::TryExecuteLocalPerceptionSlot (void)
{
  if (m_perceptionResourceState != PerceptionResourceState::RESERVED ||
      !IsLocalPerceptionResourceValid () ||
      slot_count_ != perception_slot_num_ ||
      slot_count_ == slot_num_)
    {
      return false;
    }

  return ExecutePendingPerceptionRequest ();
}

void
TdmaSatmac::DoDispose (void)
{
  Simulator::Cancel (m_localFeedbackEvent);
  m_localFeedbackWindows.clear ();
  Simulator::Cancel (m_perceptionCompletionEvent);
  m_perceptionExecuting = false;
  if (slotgroupHandlerEvent.IsRunning ())
    {
      Simulator::Cancel (slotgroupHandlerEvent);
    }
  if (slotGroupOperationEvent.IsRunning ())
    {
      Simulator::Cancel (slotGroupOperationEvent);
    }
  if (slotGroupEndEvent.IsRunning ())
    {
      Simulator::Cancel (slotGroupEndEvent);
    }
  if (midSlotListeningEvent.IsRunning ())
    {
      Simulator::Cancel (midSlotListeningEvent);
    }
  m_low->Dispose ();
  m_low = 0;
  m_device = 0;
  m_queue = 0;
  TdmaMac::DoDispose ();
}

void
TdmaSatmac::NotifyTx (Ptr<const Packet> packet)
{
  m_macTxTrace (packet);
}

void
TdmaSatmac::NotifyTxDrop (Ptr<const Packet> packet)
{
  m_macTxDropTrace (packet);
}

void
TdmaSatmac::NotifyRx (Ptr<const Packet> packet)
{
  m_macRxTrace (packet);
}

void
TdmaSatmac::NotifyPromiscRx (Ptr<const Packet> packet)
{
  m_macPromiscRxTrace (packet);
}

void
TdmaSatmac::NotifyRxDrop (Ptr<const Packet> packet)
{
  m_macRxDropTrace (packet);
}

void
TdmaSatmac::SetDevice (Ptr<TdmaNetDevice> device)
{
  m_device = device;
  m_low->SetDevice (m_device);
}

Ptr<TdmaNetDevice>
TdmaSatmac::GetDevice (void) const
{
  return m_device;
}

Ptr<TdmaMacLow>
TdmaSatmac::GetTdmaMacLow (void) const
{
  return m_low;
}

void
TdmaSatmac::SetForwardUpCallback (Callback<void, Ptr<Packet>, const WifiMacHeader*> upCallback)
{
  NS_LOG_FUNCTION (this);
  m_upCallback = upCallback;
}

void
TdmaSatmac::SetLinkUpCallback (Callback<void> linkUp)
{
  linkUp ();
}
void
TdmaSatmac::SetLinkDownCallback (Callback<void> linkDown)
{
}
void
TdmaSatmac::SetTxQueueStartCallback (Callback<bool,uint32_t> queueStart)
{
  NS_LOG_FUNCTION (this);
  m_queueStart = queueStart;
}

void
TdmaSatmac::SetTxQueueStopCallback (Callback<bool,uint32_t> queueStop)
{
  NS_LOG_FUNCTION (this);
  m_queueStop = queueStop;
}

uint32_t
TdmaSatmac::GetQueueState (uint32_t index)
{
  if (m_queue->GetMaxSize () == m_queue->GetSize ())
    {
      return 0;
    }
  else
    {
      return 1;
    }
}

uint32_t
TdmaSatmac::GetNQueues (void)
{
  //TDMA currently has only one queue
  return 1;
}


void
TdmaSatmac::SetMaxQueueSize (uint32_t size)
{
  NS_LOG_FUNCTION (this << size);
  m_queue->SetMaxSize (size);
}
void
TdmaSatmac::SetMaxQueueDelay (Time delay)
{
  NS_LOG_FUNCTION (this << delay);
  m_queue->SetMaxDelay (delay);
}


Mac48Address
TdmaSatmac::GetAddress (void) const
{
  return m_low->GetAddress ();
}
Ssid
TdmaSatmac::GetSsid (void) const
{
  return m_ssid;
}
void
TdmaSatmac::SetAddress (Mac48Address address)
{
  NS_LOG_FUNCTION (address);
  m_low->SetAddress (address);
  m_low->SetBssid (address);
}
void
TdmaSatmac::SetSsid (Ssid ssid)
{
  NS_LOG_FUNCTION (ssid);
  m_ssid = ssid;
}
Mac48Address
TdmaSatmac::GetBssid (void) const
{
  return m_low->GetBssid ();
}

void
TdmaSatmac::Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr)
{
  NS_LOG_FUNCTION (this << packet << &hdr);
  if (!m_queue->Enqueue (packet, hdr))
    {
      NotifyTxDrop (packet);
    }


#ifdef PRINT_SLOT_STATUS
  printf("I'm node %d, in slot %d, I Queue a data packet\n", global_sti, slot_count_);
#endif
  //Cannot request for channel access in tdma. Tdma schedules every node in round robin manner
  //RequestForChannelAccess();
}

void
TdmaSatmac::SetSlotTime (Time slotTime)
{
  NS_LOG_FUNCTION (this << slotTime);
  m_slotTime = slotTime.GetMicroSeconds ();
}

Time
TdmaSatmac::GetSlotTime (void) const
{
  return MicroSeconds (m_slotTime);
}

void
TdmaSatmac::SetDataRate (DataRate bps)
{
  NS_LOG_FUNCTION (this << bps);
  m_bps = bps;
}

DataRate
TdmaSatmac::GetDataRate (void) const
{
  return m_bps;
}

void
TdmaSatmac::SetWifiDownCallback (Callback<bool, Ptr<Packet>, WifiMacHeader> downCallback)
{
  m_wifiDownCallback = downCallback;
}

void
TdmaSatmac::SetWifiTxTimeCallback (Callback<Time, Ptr<const Packet>, const WifiMacHeader&> txTimeCallback)
{
  m_wifiTxTimeCallback = txTimeCallback;
}

void
TdmaSatmac::SetChannel (Ptr<SimpleWirelessChannel> c)
{
  if (c != 0)
	{
	  m_channel = c;
	  m_low->SetChannel (m_channel);
	}
}


Ptr<SimpleWirelessChannel>
TdmaSatmac::GetChannel (void) const
{
  NS_LOG_FUNCTION (this);
  return m_channel;
}

void
TdmaSatmac::SetGuardTime (Time guardTime)
{
  NS_LOG_FUNCTION (this << guardTime);
  //guardTime is based on the SimpleWirelessChannel's max range
  if (m_channel != 0)
    {
      m_guardTime = Seconds (m_channel->GetMaxRange () / 300000000.0).GetMicroSeconds ();
    }
  else
    {
      m_guardTime = guardTime.GetMicroSeconds ();
    }
}

Time
TdmaSatmac::GetGuardTime (void) const
{
  return MicroSeconds (m_guardTime);
}

void
TdmaSatmac::SetInterFrameTimeInterval (Time interFrameTime)
{
  NS_LOG_FUNCTION (interFrameTime);
  m_tdmaInterFrameTime = interFrameTime.GetMicroSeconds ();
}

Time
TdmaSatmac::GetInterFrameTimeInterval (void) const
{
  return MicroSeconds (m_tdmaInterFrameTime);
}

void TdmaSatmac::SetGlobalSti(int sti)
{
  global_sti = sti;
  if (m_perceptionBackoffRandom)
    m_perceptionBackoffRandom->SetStream (1000000 + sti);
}
int TdmaSatmac::GetGlobalSti(void) const
{
  return global_sti;
}

void TdmaSatmac::SetFrameLen(int framelen)
{
  if (m_frame_len != framelen)
    {
      ResetExpansionFeedback ();
      ResetShrinkFeedback ();
    }
  m_frame_len = framelen;
}
int TdmaSatmac::GetFrameLen(void) const
{
  return m_frame_len;
}

void TdmaSatmac::SetSlotLife(int slotlife_perframe)
{
  slot_lifetime_frame_ = slotlife_perframe;
}

int TdmaSatmac::GetSlotLife(void) const
{
  return slot_lifetime_frame_;
}

void TdmaSatmac::SetC3HThreshold(int c3h_threshold)
{
  c3hop_threshold_ = c3h_threshold;
}

int TdmaSatmac::GetC3HThreshold(void) const
{
  return c3hop_threshold_;
}

void TdmaSatmac::SetAdjThreshold(int adj_threshold)
{
  adj_free_threshold_ = adj_threshold;
}

int TdmaSatmac::GetAdjThreshold(void) const
{
  return adj_free_threshold_;
}

void TdmaSatmac::SetRandomBchIfSingle(int flag)
{
  random_bch_if_single_switch_ = flag;
}

int TdmaSatmac::GetRandomBchIfSingle(void) const
{
  return random_bch_if_single_switch_;
}

int TdmaSatmac::getChooseBchRandomSwitch() const {
	return choose_bch_random_switch_;
}

void TdmaSatmac::setChooseBchRandomSwitch(int chooseBchRandomSwitch) {
	choose_bch_random_switch_ = chooseBchRandomSwitch;
}

void TdmaSatmac::SetAdjEnable(int flag)
{
  adj_ena_ = flag;
}

int TdmaSatmac::GetAdjEnable(void) const
{
  return adj_ena_;
}

void TdmaSatmac::SetAdjFrameEnable(int flag)
{
  adj_frame_ena_ = flag;
}

int TdmaSatmac::GetAdjFrameEnable(void) const
{
  return adj_frame_ena_;
}

void TdmaSatmac::SetAdjFrameLowerBound(int lowerbound)
{
  adj_frame_lower_bound_ = lowerbound;
}

int TdmaSatmac::GetAdjFrameLowerBound(void) const
{
  return adj_frame_lower_bound_;
}

void TdmaSatmac::SetAdjFrameUpperBound(int upperbound)
{
  adj_frame_upper_bound_ = upperbound;
}

int TdmaSatmac::GetAdjFrameUpperBound(void) const
{
  return adj_frame_upper_bound_;
}

void TdmaSatmac::SetSlotMemory(int flag)
{
  slot_memory_ = flag;
}

int TdmaSatmac::GetSlotMemory(void) const
{
  return slot_memory_;
}

void TransmissionListenerUseless::EndTxNoAck()
{
	  txok = true;
}

void
TdmaSatmac::Enqueue (Ptr<const Packet> packet, Mac48Address to, Mac48Address from)
{
  NS_LOG_FUNCTION (this << packet << to << from);
  WifiMacHeader hdr;
  hdr.SetType (WIFI_MAC_DATA);
  hdr.SetAddr1 (to);
  hdr.SetAddr2 (GetAddress ());
  hdr.SetAddr3 (from);
  hdr.SetDsFrom ();
  hdr.SetDsNotTo ();
  Queue (packet, hdr);
}
void
TdmaSatmac::Enqueue (Ptr<const Packet> packet, Mac48Address to)
{
  NS_LOG_FUNCTION (this << packet << to);
  WifiMacHeader hdr;
  hdr.SetType (WIFI_MAC_DATA);
  hdr.SetAddr1 (to);
  hdr.SetAddr2 (GetAddress ());
  hdr.SetAddr3 (m_low->GetAddress ());
  hdr.SetDsFrom ();
  hdr.SetDsNotTo ();
  Queue (packet, hdr);
  NS_LOG_FUNCTION (this << packet << to);
}

void TdmaSatmac::Enqueue (Ptr<const Packet> packet, WifiMacHeader hdr)
{
	Queue (packet, hdr);
}

bool
TdmaSatmac::SupportsSendFrom (void) const
{
  return true;
}

void
TdmaSatmac::TxOk (const WifiMacHeader &hdr)
{
}
void
TdmaSatmac::TxFailed (const WifiMacHeader &hdr)
{
}

void
TdmaSatmac::TxQueueStart (uint32_t index)
{
  NS_ASSERT (index < GetNQueues ());
  m_queueStart (index);
}
void
TdmaSatmac::TxQueueStop (uint32_t index)
{
  NS_ASSERT (index < GetNQueues ());
  m_queueStop (index);
}

void TdmaSatmac::show_slot_occupation() {
	int i,free_count = 0;
	std::map<unsigned int,int> omap;
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
	for(i=0 ; i < m_frame_len; i++){
		if(fi_local_[i].busy== SLOT_FREE)
			free_count++;
		else {
			if (omap[fi_local_[i].sti])
				NS_LOG_DEBUG("Node " << fi_local_[i].sti <<" has occupied more than one slot!");
			else
				omap[fi_local_[i].sti] = 1;
		}
	}
	NS_LOG_DEBUG("FREE SLOT: " << free_count);
}

void TdmaSatmac::clear_others_slot_status() {
	slot_tag *fi_local = this->collected_fi_->slot_describe;
	int count;
	for (count=0; count < m_frame_len; count++){
		if (fi_local[count].sti != global_sti) {
			fi_local[count].busy = SLOT_FREE;
			fi_local[count].sti = 0;
			fi_local[count].count_2hop = 0;
			fi_local[count].count_3hop = 0;
			fi_local[count].psf = 0;
			fi_local[count].locker = 0;
			fi_local[count].resource_demand_type = RESOURCE_DEMAND_NONE;
		}
	}
}

//初始化一个fi记录
void TdmaSatmac::clear_FI(Frame_info *fi){
	//fi->frame_len;
	//fi->index;
	//fi->sti;
	fi->valid_time = 0;
	fi->remain_time = 0;
	fi->recv_slot = -1;
	if(fi->slot_describe != NULL){
		delete[] fi->slot_describe;
	}
	fi->slot_describe = new slot_tag[512];
}

/*
 * allocate a new fi and add insert in the head of received_fi_list;
 */
Frame_info * TdmaSatmac::get_new_FI(int slot_count){
	Frame_info *newFI= new Frame_info(slot_count);
//	newFI->next_fi = this->received_fi_list_;
	Frame_info *tmp;

	if (received_fi_list_ == NULL)
		received_fi_list_ = newFI;
	else {
		for (tmp = received_fi_list_; tmp->next_fi != NULL; tmp = tmp->next_fi) {}
		tmp->next_fi = newFI;
	}
	newFI->next_fi = NULL;

	return newFI;
}

void TdmaSatmac::print_slot_status(void) {
	slot_tag *fi_local = this->collected_fi_->slot_describe;
	int i, count;
	int free_count_ths = 0, free_count_ehs = 0;
	for(i=0 ; i < m_frame_len; i++){
		if (fi_local[i].busy== SLOT_FREE)
			free_count_ths++;
		if(fi_local[i].busy== SLOT_FREE && fi_local[i].count_3hop == 0)
			free_count_ehs++;
	}
	NS_LOG_DEBUG("I'm node "<<global_sti<<" in slot " <<slot_count_<<" FreeThs: "<<free_count_ths<<", Ehs "
			<<free_count_ehs<<" total "<< m_frame_len<<" status: ");
	for (count=0; count < m_frame_len; count++){
		NS_LOG_DEBUG("|| "<< fi_local[count].sti<<" ");
		switch (fi_local[count].busy) {
		case SLOT_FREE:
			NS_LOG_DEBUG("(0,0) ");
			break;
		case SLOT_1HOP:
			NS_LOG_DEBUG("(1,0) ");
			break;
		case SLOT_2HOP:
			NS_LOG_DEBUG("(0,1) ");
			break;
		case SLOT_COLLISION:
			NS_LOG_DEBUG("(1,1) ");
			break;
		}

		// 本地表记录的资源类型，与busy占用状态分别显示。
		const char* resourceType = "UNKNOWN";
		switch (fi_local[count].resource_demand_type) {
		case RESOURCE_DEMAND_NONE: resourceType = "NONE"; break;
		case RESOURCE_DEMAND_COMMUNICATION: resourceType = "COMM"; break;
		case RESOURCE_DEMAND_PERCEPTION: resourceType = "PERCEPTION"; break;
		}
		NS_LOG_DEBUG("type:" << resourceType);
		NS_LOG_DEBUG("c:"<< fi_local[count].count_2hop<<"/"<<fi_local[count].count_3hop<<" ");
	}
	NS_LOG_DEBUG("");
}

bool TdmaSatmac::isNewNeighbor(int sid) {
	slot_tag *fi_local = this->collected_fi_->slot_describe;
	int count;
	for (count=0; count < m_frame_len; count++){
		if (fi_local[count].sti == sid)
			return false;
	}
	return true;
}

/* This function is used to pick up a random slot of from those which is free. */
int TdmaSatmac::determine_BCH(bool strict){
	//std::cout<<"Node: "<<this->getNodePtr()->GetId()<<" determine_BCH "<<Simulator::Now().GetMicroSeconds()<<std::endl;
	int i=0,chosen_slot=0;
//	int loc;
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
//	int s1c[256];
	int s2c[256];
	int s0c[256];
	int s0_1c[128];
	int s0_2c[128];
//	int s2_1c[128];


//	int s1c_num = 0, s2_1c_num = 0;
	int s2c_num = 0, s0c_num = 0;
	int s0_1c_num = 0;
	int s0_2c_num = 0;
	int free_count_ths = 0, free_count_ehs = 0;

	for(i=0 ; i < m_frame_len; i++){
		if((fi_local_[i].busy== SLOT_FREE || (!strict && fi_local_[i].sti==global_sti)) &&
		   !fi_local_[i].locker &&
		   fi_local_[i].resource_demand_type != RESOURCE_DEMAND_PERCEPTION) {
			if (vemac_mode_) {
				if (i < m_frame_len/2)
					s0_1c[s0_1c_num++] = i;
				else
					s0_2c[s0_2c_num++] = i;
			} else if (adj_ena_) {
				s2c[s2c_num++] = i;
//				if (i < m_frame_len/2)
//					s2_1c[s2_1c_num++] = i;

				if (fi_local_[i].count_3hop  == 0) {
					s0c[s0c_num++] = i;
//					s1c[s1c_num++] = i;
					if (i < m_frame_len/2)
						s0_1c[s0_1c_num++] = i;
				} else if (fi_local_[i].count_3hop < c3hop_threshold_ ){
//					s1c[s1c_num++] = i;
				}

			} else {
				s0c[s0c_num++] = i;
			}
		}
	}
	if (vemac_mode_) {

		if (direction_ > 0) {
			if (s0_1c_num > 0) {
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s0_1c_num-1);
				return s0_1c[chosen_slot];
			} else if (s0_2c_num > 0) {
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s0_2c_num-1);
				return s0_2c[chosen_slot];
			} else
				return -1;
		} else {
			if (s0_2c_num > 0) {
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s0_2c_num-1);
				return s0_2c[chosen_slot];
			} else if (s0_1c_num > 0) {
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s0_1c_num-1);
				return s0_1c[chosen_slot];
			} else
				return -1;
		}
	}


	for(i=0 ; adj_frame_ena_ && i < m_frame_len; i++){
		if (fi_local_[i].busy== SLOT_FREE)
			free_count_ths++;
		if(fi_local_[i].busy== SLOT_FREE && fi_local_[i].count_3hop == 0)
			free_count_ehs++;
	}

	//Choose slot only in the fist half of frame (when adjusting slot)
	if (adj_frame_ena_&& m_frame_len > adj_frame_lower_bound_
					  &&  (((float)(m_frame_len - free_count_ehs))/m_frame_len) <= frameadj_cut_ratio_ehs_
					  && (((float)(m_frame_len - free_count_ths))/m_frame_len) <= frameadj_cut_ratio_ths_)
	{
		if (s0_1c_num != 0) {
			chosen_slot = m_uniformRandomVariable->GetInteger (0, s0_1c_num-1);
			return s0_1c[chosen_slot];
		}
	}

	if (testmode_init_flag_ && choose_bch_random_switch_ == 2) {
		testmode_init_flag_ = 0;
		switch (global_sti) {
		case 1: return 0;
		case 2: return 1;
		case 3: return 2;
		case 4: return 0;
		default: return global_sti -1;
		}
	}

	if (!adj_ena_) {
		if (s0c_num > 0) {
			chosen_slot = m_uniformRandomVariable->GetInteger (0, s0c_num-1);
			return s0c[chosen_slot];
		} else {

//	show_slot_occupation();
//	print_slot_status();

			return -1;
		}
	} else {
		if (/*strict &&*/ s0c_num >= adj_free_threshold_) {
			if (choose_bch_random_switch_) {
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s0c_num-1);
			} else
				chosen_slot = 0;
			return s0c[chosen_slot];
		} else if (s2c_num != 0) {
			if (choose_bch_random_switch_)
				chosen_slot = m_uniformRandomVariable->GetInteger (0, s2c_num-1);
			else
				chosen_slot = 0;
			return s2c[chosen_slot];
		} else {

//	show_slot_occupation();
//	print_slot_status();

			return -1;
		}
	}

}

void
TdmaSatmac::Receive (Ptr<Packet> packet, const WifiMacHeader *hdr)
{
    if (hdr->IsSatmacData())
  	{
		if (m_start_delay_frames > 0)
			return;
		recvFI(packet);
		SlotGroupTag sg_tag;
		if(packet->PeekPacketTag(sg_tag))
		{
			//std::cout<<"recv a sgi "<<std::endl;
			merge_sgi(sg_tag);
		}
		recv_fi_count_++;
  	}
	else
	{
		ForwardUp (packet, hdr);
	}
}

void
TdmaSatmac::ForwardUp (Ptr<Packet> packet, const WifiMacHeader *hdr)
{
  //NotifyRx(packet);

	m_upCallback (packet, hdr);
}


/**
 * 把收到的FI包解序列化后存到received_fi_list_中。
 */
void TdmaSatmac::recvFI(Ptr<Packet> p){
	unsigned int bit_pos=7, byte_pos=0;
 	unsigned long value=0;
	unsigned int recv_fi_frame_fi = 0;
	unsigned int i=0;
	unsigned int tmp_sti;

	//unsigned int bit_remain,index;
	Frame_info *fi_recv;
	satmac::FiHeader fihdr;
	//unsigned char buffer = p->accessdata();
	p->RemoveHeader(fihdr);

	value = fihdr.decode_value(byte_pos,bit_pos,BIT_LENGTH_STI);
	tmp_sti = (unsigned int)value;

	value = fihdr.decode_value(byte_pos,bit_pos,BIT_LENGTH_FRAMELEN);
	if (adj_frame_ena_)
		recv_fi_frame_fi = pow(2, value);
	else
		recv_fi_frame_fi = m_frame_len;
	
	fi_recv = this->get_new_FI(recv_fi_frame_fi);
	fi_recv->sti = tmp_sti;
	fi_recv->frame_len = recv_fi_frame_fi;
	fi_recv->recv_slot = this->slot_count_;
	//fi_recv->type = TYPE_FI;

	fi_recv->valid_time = this->m_frame_len;
	fi_recv->remain_time = fi_recv->valid_time;

//
//	for (int j = 0; j < tlen; j++)
//		printf("%x ", buffer[j]);
//	printf("\n");

	for(i=0; i<(unsigned int)recv_fi_frame_fi; i++){
		fihdr.decode_slot_tag(byte_pos, bit_pos, i, fi_recv);
		if (fi_recv->slot_describe[i].resource_demand_type ==
		    RESOURCE_DEMAND_PERCEPTION)
		  {
		    ++received_perception_fi_slot_count_;
		  }
	}

//	NS_LOG_DEBUG("slot "<<slot_count_<<" node "<<global_sti<<" recv a FI from node "<<fi_recv->sti<<": ");
//	for(i=0; i<(unsigned int)recv_fi_frame_fi; i++){
//		slot_tag* fi=fi_recv->slot_describe;
//		NS_LOG_DEBUG("|"<<fi[i].sti<<" b:"<<fi[i].busy<<" c:"<<fi[i].count_2hop);
//	}
#ifdef PRINT_SLOT_STATUS
//    std::ofstream out (m_traceOutFile, std::ios::app);
//    //*m_log_lpf_stream->GetStream()
//	out << "Time:"<<Simulator::Now().GetMicroSeconds()<<"  slot "<<slot_count_<<", node "<<global_sti<<
//			"recv a FI from node "<<fi_recv->sti<<": " ;
//	for(i=0; i<(unsigned int)recv_fi_frame_fi; i++){
//		slot_tag* fi=fi_recv->slot_describe;
//		out << "|"<<fi[i].sti<<" b:"<<fi[i].busy<<" c:"<<fi[i].count_2hop<<" ";
//	}
//	out<<std::endl;
//	out.close ();
	printf("Time: %ld  ", Simulator::Now().GetMicroSeconds());
	printf("slot %d, node %d recv a FI from node %d, loc: %.1f,%.1f", slot_count_, global_sti, fi_recv->sti,
			(this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().x,(this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().y);
	for(i=0; i<(unsigned int)recv_fi_frame_fi; i++){
		slot_tag* fi=fi_recv->slot_describe;
		printf("|%d b:%d c:%d ", fi[i].sti, fi[i].busy, fi[i].count_2hop);
	}
	printf("\n");


#endif
	return;
}

void TdmaSatmac::merge_fi(Frame_info* base, Frame_info* append, Frame_info* decision){
	int count=0;
	slot_tag *fi_local_ = base->slot_describe;
	slot_tag *fi_append = append->slot_describe;
	slot_tag recv_tag;
	int recv_fi_frame_len = append->frame_len;

//	printf("I'm n%d, start merge fi from n %d\n", global_sti,append->sti);
	// status of our BCH should be updated first.
	for (count=0; count < m_frame_len; count++){
		if (count >= recv_fi_frame_len)
			break;
		recv_tag = fi_append[count];
		
        // 此处仅处理已写入的感知声明；未通告候选不写表，不进入自身冲突分支。
        // 空白转告不证明冲突，不能把尚未传播当失败。
        // 明确的异主占用或本资源冲突反馈仍必须使自身资源失效。
        if (fi_local_[count].sti == global_sti &&
            fi_local_[count].resource_demand_type == RESOURCE_DEMAND_PERCEPTION)
          {
            // 与通信自身BS一致：邻居报告的异主两跳占用仅作为三跳计数，
            // 不据此撤销本节点的感知声明；已有冲突也不会被这条信息清除。
            if (recv_tag.sti != 0 && recv_tag.sti != global_sti &&
                recv_tag.busy == SLOT_2HOP)
              {
                fi_local_[count].count_3hop += recv_tag.count_2hop;
                continue;
              }
            if (fi_local_[count].busy != SLOT_COLLISION &&
                (recv_tag.busy == SLOT_COLLISION ||
                (recv_tag.sti != 0 && recv_tag.sti != global_sti &&
                 recv_tag.busy == SLOT_1HOP) ||
                (recv_tag.sti == global_sti && recv_tag.busy == SLOT_FREE)))
              {
                fi_local_[count].busy = SLOT_COLLISION;
                fi_local_[count].life_time = slot_lifetime_frame_;
              }
            continue;
          }
		if (fi_local_[count].sti == global_sti ) {//我自己的时隙
//			if (count != slot_num_ && count != slot_adj_candidate_) {
////				printf("I'm node %d, I recv a strange pkt..\n",global_sti);
//				continue;
//			}
			if (fi_local_[count].sti != recv_tag.sti && recv_tag.sti != 0) {//FI记录的id和我不一致
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						if (recv_tag.psf > fi_local_[count].psf) {
							fi_local_[count].life_time = slot_lifetime_frame_;
							fi_local_[count].sti = recv_tag.sti;
							fi_local_[count].count_2hop ++;
							fi_local_[count].count_3hop += recv_tag.count_2hop;
							if (recv_tag.sti == append->sti) { //FI发送者是该时隙的占有者
								fi_local_[count].busy = SLOT_1HOP;
							} else {
								fi_local_[count].busy = SLOT_2HOP;						
							}
							ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						} else if (recv_tag.psf == fi_local_[count].psf) {
							fi_local_[count].busy = SLOT_COLLISION;
						}
						break;
					case SLOT_2HOP:
						fi_local_[count].count_3hop += recv_tag.count_2hop;
						break;
					case SLOT_FREE:
						//出现了隐藏站
						fi_local_[count].busy = SLOT_COLLISION;
						break;
					case SLOT_COLLISION:
						fi_local_[count].life_time = slot_lifetime_frame_;
						fi_local_[count].sti = recv_tag.sti;
						fi_local_[count].count_2hop = 1;
						fi_local_[count].count_3hop = 1;
						fi_local_[count].busy = SLOT_2HOP;
						ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						break;
				}
			} else if (fi_local_[count].sti == recv_tag.sti){ //FI记录的id和我一致
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
//						if (recv_tag.count_2hop > 1)
//							fi_local_[count].count_3hop += recv_tag.count_2hop;
						break;
					case SLOT_2HOP:
//						//出现了隐藏站
//						fi_local_[count].busy = SLOT_COLLISION;
						break;
					case SLOT_FREE:
						//出现了隐藏站
						fi_local_[count].busy = SLOT_COLLISION;
						break;
					case SLOT_COLLISION:
						break;
				}
			} else { //STI-slot == 0
				if (recv_tag.busy == SLOT_FREE && count != slot_adj_candidate_) {
					if (!isNewNeighbor(append->sti)) {
						//出现了隐藏站
						fi_local_[count].busy = SLOT_COLLISION;
					}
				} else {
					//error state.
				}
			}
		}
	}

	//遍历每一个时隙
	for (count=0; count < ((recv_fi_frame_len > m_frame_len)?recv_fi_frame_len:m_frame_len); count++){
		if (count == recv_fi_frame_len)
			break;

		if (count >= m_frame_len ) {
			if (fi_local_[count].sti != 0)
				printf("merge_fi: node %d Protocol ERROR!!\n", global_sti);
		}

 		if (fi_local_[count].locker == 1)
			continue;

		//merge the recv_tag to fi_local_[slot_pos]
		recv_tag = fi_append[count];
		if (fi_local_[count].sti == global_sti || recv_tag.sti == global_sti)
			continue;
		else if (fi_local_[count].busy == SLOT_1HOP && fi_local_[count].sti != global_sti) {//直接邻居占用
			if (fi_local_[count].sti != recv_tag.sti && recv_tag.sti != 0) {
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						if (recv_tag.sti == append->sti) { //FI发送者是该时隙的占有者
							if (recv_tag.psf > fi_local_[count].psf) {
								fi_local_[count].life_time = slot_lifetime_frame_;
								fi_local_[count].sti = recv_tag.sti;
								fi_local_[count].count_2hop ++;
								fi_local_[count].count_3hop += recv_tag.count_2hop;
								fi_local_[count].busy = SLOT_1HOP;
								ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
							} else if (recv_tag.psf == fi_local_[count].psf) {
								fi_local_[count].life_time = slot_lifetime_frame_;
								fi_local_[count].busy = SLOT_COLLISION;
							}
						} else {
							fi_local_[count].count_2hop ++;
							fi_local_[count].count_3hop += recv_tag.count_2hop;
						}
						break;
					case SLOT_2HOP:
						fi_local_[count].count_3hop += recv_tag.count_2hop;
						break;
					case SLOT_FREE:
						break;
					case SLOT_COLLISION:
						fi_local_[count].life_time = slot_lifetime_frame_;
						fi_local_[count].sti = recv_tag.sti;
						fi_local_[count].count_2hop = 1;
						fi_local_[count].count_3hop = 1;
						fi_local_[count].busy = SLOT_2HOP;
						ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						break;
				}
			} else if (fi_local_[count].sti == recv_tag.sti){ //FI记录的id和我一致
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						if (recv_tag.sti == append->sti) { //FI发送者是该时隙的占有者
								fi_local_[count].life_time = slot_lifetime_frame_;
							ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
							if (fi_local_[count].c3hop_flag == 0) {
								fi_local_[count].count_2hop ++;
								fi_local_[count].count_3hop += recv_tag.count_2hop;
								fi_local_[count].c3hop_flag = 1;
							}
						} else {
							fi_local_[count].existed = 1;
							// do nothing.
						}

						break;
					case SLOT_2HOP:
					case SLOT_FREE:
					case SLOT_COLLISION:
						break;
				}
			} else { //STI-slot == 0
				if (append->sti == fi_local_[count].sti) {
					fi_local_[count].life_time = 0;
					fi_local_[count].sti = 0;
					fi_local_[count].count_2hop = 0;
					fi_local_[count].count_3hop = 0;
					fi_local_[count].busy = SLOT_FREE;
					fi_local_[count].locker = 1;
					fi_local_[count].resource_demand_type = RESOURCE_DEMAND_NONE;
 				}
			}
		}else if (fi_local_[count].busy == SLOT_2HOP) {//两跳邻居占用
			if (fi_local_[count].sti != recv_tag.sti && recv_tag.sti != 0) {
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						fi_local_[count].count_2hop ++;
						fi_local_[count].count_3hop += recv_tag.count_2hop;
						ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						break;
					case SLOT_2HOP:
					case SLOT_FREE:
						break;
					case SLOT_COLLISION:
						fi_local_[count].life_time = slot_lifetime_frame_;
						fi_local_[count].sti = recv_tag.sti;
						fi_local_[count].count_2hop = 1;
						fi_local_[count].count_3hop = 1;
						fi_local_[count].busy = SLOT_2HOP;
						ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						break;
				}	
			} else if (fi_local_[count].sti == recv_tag.sti){ //FI记录的id和我一致
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						if (recv_tag.sti == append->sti) { //FI发送者是该时隙的占有者
							fi_local_[count].busy = SLOT_1HOP;
							fi_local_[count].life_time = slot_lifetime_frame_;
							ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
							if (fi_local_[count].c3hop_flag == 0) {
								fi_local_[count].c3hop_flag = 1;
								fi_local_[count].count_2hop ++;
								fi_local_[count].count_3hop += recv_tag.count_2hop;
							}
						} else {
							fi_local_[count].life_time = slot_lifetime_frame_;
							if (fi_local_[count].c3hop_flag == 0) {
								fi_local_[count].c3hop_flag = 1;
								fi_local_[count].count_2hop ++;
								fi_local_[count].count_3hop += recv_tag.count_2hop;
							}
						}
						break;
					case SLOT_2HOP:
					case SLOT_FREE:
					case SLOT_COLLISION:		
						break;
				}				
			} else { //STI-slot == 0
				if (append->sti == fi_local_[count].sti) {
					fi_local_[count].life_time = 0;
					fi_local_[count].sti = 0;
					fi_local_[count].count_2hop = 0;
					fi_local_[count].count_3hop = 0;
					fi_local_[count].busy = SLOT_FREE;
					fi_local_[count].locker = 1;
					fi_local_[count].resource_demand_type = RESOURCE_DEMAND_NONE;
 				}
			}
		} else if (fi_local_[count].busy == SLOT_FREE && fi_local_[count].sti == 0){ //空闲时隙
			if (fi_local_[count].sti != recv_tag.sti) {
				switch (recv_tag.busy)
				{
					case SLOT_1HOP:
						fi_local_[count].life_time = slot_lifetime_frame_;
						fi_local_[count].sti = recv_tag.sti;
						fi_local_[count].count_2hop = 1;
						fi_local_[count].count_3hop = recv_tag.count_2hop;
						fi_local_[count].c3hop_flag = 1;
							if (recv_tag.sti == append->sti) { //FI发送者是该时隙的占有者
								fi_local_[count].busy = SLOT_1HOP;
							} else {
								fi_local_[count].busy = SLOT_2HOP;						
							}
							ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
							break;
					case SLOT_2HOP:
						fi_local_[count].count_3hop += recv_tag.count_2hop;
						break;
					case SLOT_FREE:
						break;
					case SLOT_COLLISION:
						fi_local_[count].life_time = slot_lifetime_frame_;
						fi_local_[count].sti = recv_tag.sti;
						fi_local_[count].count_2hop = 1;
						fi_local_[count].count_3hop = 1;
						fi_local_[count].busy = SLOT_2HOP;
						ApplyReceivedResourceDemandType (fi_local_[count], recv_tag);
						break;
				}	
			}
		}

		if (count >= m_frame_len && fi_local_[count].sti != 0) {
			NS_LOG_DEBUG("I'm node "<<global_sti<<" I restore frame len from "<<m_frame_len<<" to "<<recv_fi_frame_len);
			m_frame_len = recv_fi_frame_len;
            ResetShrinkFeedback ();
            ResetExpansionFeedback (); // 采用邻居的新帧长后，不再使用旧扩帧请求。
		}
	}
	return;
}

bool TdmaSatmac::isSingle(void) {
	slot_tag *fi_local = this->collected_fi_->slot_describe;
	int count;
	for (count=0; count < m_frame_len; count++){
		if (fi_local[count].sti != 0 && fi_local[count].sti != global_sti)
			return false;
	}
	return true;
}

/*
 * reduce the remain_time of each of received_fi_list_
 * if the argument time ==0 then clear the received_fi_list_;
 */
void TdmaSatmac::fade_received_fi_list(int time){
	Frame_info *current, *previous;
	current=this->received_fi_list_;
	previous=NULL;

	while(current != NULL){
		current->remain_time -= time;
		if(current->remain_time <= 0 || time == 0){
			if(previous == NULL){
				this->received_fi_list_ = current->next_fi;
				delete current;
				current = this->received_fi_list_;
				continue;
			}
			else{
				previous->next_fi= current->next_fi;
				delete current;
				current = previous->next_fi;
				continue;
			}
		}
		else{
			previous = current;
			current = current->next_fi;
		}
	}
}
void TdmaSatmac::synthesize_fi_list(){
	Frame_info * processing_fi = received_fi_list_;
	int count;
	slot_tag *fi_local = this->collected_fi_->slot_describe;
	bool unlock_flag = 0;

	if (node_state_ != NODE_LISTEN && slot_memory_) {
		for (count=0; count < m_frame_len; count++){
			if (fi_local[count].locker && fi_local[count].sti != 0) {
				fi_local[count].locker = 0; //the locker must be locked in the last frame.

			} else if (fi_local[count].locker)
				unlock_flag = 1;

			if ((fi_local[count].sti == global_sti && (count == slot_num_ || count == slot_adj_candidate_ ||
                     (IsLocalPerceptionResourceSlot (count) &&
                      fi_local[count].busy == SLOT_1HOP &&
                      fi_local[count].resource_demand_type == RESOURCE_DEMAND_PERCEPTION)))
					|| (fi_local[count].sti == 0 && fi_local[count].busy == SLOT_FREE))
				continue;
			if (fi_local[count].life_time > 0)
				fi_local[count].life_time--;

			if (fi_local[count].life_time == 0) {
				if (fi_local[count].busy == SLOT_2HOP) {
					fi_local[count].busy = SLOT_FREE;
					fi_local[count].sti = 0;
					fi_local[count].count_2hop = 0;
					fi_local[count].count_3hop = 0;
					fi_local[count].psf = 0;
					fi_local[count].c3hop_flag = 0;
					fi_local[count].life_time = 0;
					fi_local[count].locker = 0;
					fi_local[count].resource_demand_type = RESOURCE_DEMAND_NONE;
				} else if (fi_local[count].busy == SLOT_1HOP && fi_local[count].existed == 1) {
					fi_local[count].busy = SLOT_2HOP;
					fi_local[count].life_time = slot_lifetime_frame_-1;
					fi_local[count].locker = 0;
				} else  {
					fi_local[count].busy = SLOT_FREE;
					fi_local[count].sti = 0;
					fi_local[count].count_2hop = 0;
					fi_local[count].count_3hop = 0;
					fi_local[count].psf = 0;
					fi_local[count].c3hop_flag = 0;
					fi_local[count].life_time = 0;
					fi_local[count].locker = 1; // lock the status for one frame.
					fi_local[count].resource_demand_type = RESOURCE_DEMAND_NONE;
				}

			} else if (fi_local[count].busy != SLOT_COLLISION
					&& fi_local[count].life_time == 0) {

				fi_local[count].busy = SLOT_FREE;
				fi_local[count].resource_demand_type = RESOURCE_DEMAND_NONE;
			}

			fi_local[count].existed = 0;
		}
	}

	while(processing_fi != NULL){
		merge_fi(this->collected_fi_, processing_fi, this->decision_fi_);
		processing_fi = processing_fi->next_fi;
	}

	if (unlock_flag) {
		for (count=0; count < m_frame_len; count++){
			if (fi_local[count].locker && fi_local[count].sti == 0) {
				fi_local[count].locker = 0; //the locker must be locked in the last frame.
			}
		}
	}
	
	print_slot_status();

}

bool TdmaSatmac::adjust_is_needed(int slot_num) {
	slot_tag *fi_collection = this->collected_fi_->slot_describe;
	int i,free_count_ths = 0, free_count_ehs = 0;

	int s0_1c_num = 0;

	for(i=0 ; i < m_frame_len; i++){
		if (fi_collection[i].busy== SLOT_FREE)
			free_count_ths++;  //两跳范围内空闲时隙数量
		if(fi_collection[i].busy== SLOT_FREE && fi_collection[i].count_3hop == 0) 
		{
			free_count_ehs++;//三跳范围内空闲时隙数量
			if (i < m_frame_len/2)
				s0_1c_num++;
		}
	}

	// if(node_state_ == NODE_WORK_FI)
	// {
	// 	std::cout<<(((float)(m_frame_len - free_count_ths))/m_frame_len)<<std::endl;
	// 	std::cout<<this->get_available_slot_group_ratio()<<std::endl;
	// }

	if (adj_ena_ && fi_collection[slot_num].count_3hop >= c3hop_threshold_ && free_count_ehs >= adj_free_threshold_) 
	{
		return true;
	} 
	else if (adj_frame_ena_ && slot_num >= m_frame_len/2
			&& m_frame_len > adj_frame_lower_bound_
			&& (((float)(m_frame_len - free_count_ehs))/m_frame_len) <= frameadj_cut_ratio_ehs_
			&& (((float)(m_frame_len - free_count_ths))/m_frame_len) <= frameadj_cut_ratio_ths_
			&& s0_1c_num != 0)
		return true;
	// 原非周期性 CSMA 时隙组调整入口暂时停用，保留以便恢复。
//	else if(adj_ena_sg 
//			&&  (((float)(m_frame_len - free_count_ths))/m_frame_len) > adjRatio_low_sg
//			&&  (((float)(m_frame_len - free_count_ths))/m_frame_len) < adjRatio_high_sg
//			//&& this->get_available_slot_group_ratio() <= 0.5
//			&& isNeedSg)
//		{
//			isNeed_adj_Sg = 1;
//			return true;
//		}
	else
		return false;
}


void TdmaSatmac::adjFrameLen()
{
	if (!adj_frame_ena_)
		return;
	//calculate slot utilization
	int i;
	int free_count_ths = 0, free_count_ehs = 0;
	float utilrate_ths, utilrate_ehs;
	bool cutflag = true;
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
	for(i=0 ; i < m_frame_len; i++)
	{
		if(fi_local_[i].busy != SLOT_FREE)
		{
			if (i >= m_frame_len/2)
				cutflag = false;
		}
		if (fi_local_[i].busy== SLOT_FREE)
			free_count_ths++;
		if(fi_local_[i].busy== SLOT_FREE && fi_local_[i].count_3hop == 0)
			free_count_ehs++;
	}
	//TODO
	bool slotGroupUsed = false;
	for(int i =0; i < m_frame_len / slot_group_length; i++)
	{
		if(m_sg_info[i].sg_busy != SLOT_GROUP_FREE)
		{
			if(i >= m_frame_len/slot_group_length/2)
			{
				slotGroupUsed = true;
			}
		}
	}

	utilrate_ths = (float)(m_frame_len - free_count_ths)/m_frame_len;
	utilrate_ehs = (float)(m_frame_len - free_count_ehs)/m_frame_len;
	if (free_count_ths <= adj_free_threshold_)
		utilrate_ths = 1;
	if (free_count_ehs <= adj_free_threshold_)
		utilrate_ehs = 1;

  // 只保护整段仍可用且会越过目标帧边界的申请；已声明资源由cutflag保护。
  const bool wouldCutPendingPerception =
      m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
      !m_perceptionClaimPrepared &&
      IsPerceptionAllocationValid () &&
      static_cast<uint64_t> (perception_slot_num_) + perception_slot_count_ >
          static_cast<uint64_t> (m_frame_len / 2);

  const bool originalShrink =
      utilrate_ths <= frameadj_cut_ratio_ths_ &&
      utilrate_ehs <= frameadj_cut_ratio_ehs_;
  const bool feedbackShrink =
      m_feedbackShrinkPending && utilrate_ths <= 0.5 && utilrate_ehs <= 0.8;

	// 保留原占用率扩帧；新增本节点服务反馈分支
	const int previousFrameLength = m_frame_len;
	if ((utilrate_ehs >= frameadj_exp_ratio_ || m_feedbackExpandPending) &&
	    m_frame_len < adj_frame_upper_bound_)
	{
		m_frame_len *= 2;
	}
	else if (cutflag
            && !wouldCutPendingPerception
            && (originalShrink || feedbackShrink)
			&& m_frame_len > adj_frame_lower_bound_
			&& !slotGroupUsed)
	{
		m_frame_len /= 2;
	}

	if (m_frame_len != previousFrameLength) {
    //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " frame " << previousFrameLength << "->" << m_frame_len << " free=" << free_count_ehs << " feedback=" << m_feedbackExpandPending << std::endl;
		ResetExpansionFeedback ();
        ResetShrinkFeedback ();
 }
  else if ((originalShrink || feedbackShrink) && !slotGroupUsed)
    {
      // 调用来自正常BS流程中“未选择BS迁移候选”的分支。
      // Begin内部检查帧长下限、工作状态、旧块有效性和是否已有迁移。
      BeginPerceptionMove ();
    }

	switch (m_frame_len) {
	case 16:
		adj_free_threshold_ = 3;
		break;
	case 32:
		adj_free_threshold_ = 3;
		break;
	case 64:
		adj_free_threshold_ = 4;
		break;
	case 128:
		adj_free_threshold_ = 5;
		break;
	default:
		adj_free_threshold_ = 5;
	}
}


Time
TdmaSatmac::CalculateTxTime (Ptr<const Packet> packet)
{
  NS_LOG_FUNCTION (*packet);
  NS_ASSERT_MSG (packet->GetSize () < 1500,"PacketSize must be less than 1500B, it is: " << packet->GetSize ());
  return m_bps.CalculateBytesTxTime (packet->GetSize ());
}

Time
TdmaSatmac::CalculateTxTime (Ptr<const Packet> packet, const WifiMacHeader& hdr)
{
  if (!m_wifiTxTimeCallback.IsNull ())
    {
      return m_wifiTxTimeCallback (packet, hdr);
    }
  return CalculateTxTime (packet);
}

const char*
TdmaSatmac::GetPerceptionResourceStateName () const
{
  switch (m_perceptionResourceState)
    {
    case PerceptionResourceState::REQUESTING: return "requesting";
    case PerceptionResourceState::RESERVED: return "reserved";
    default: return "none";
    }
}

void
TdmaSatmac::BackoffPerceptionRequest ()
{
  if (!m_perceptionBackoffRandom)
    {
      m_perceptionBackoffRandom = CreateObject<UniformRandomVariable> ();
      m_perceptionBackoffRandom->SetStream (1000000 + global_sti);
    }
  m_perceptionRetryAt = Simulator::Now () +
      GetSlotTime () * m_frame_len * m_perceptionBackoffRandom->GetInteger (1, 3);
}

bool
TdmaSatmac::IsPerceptionAllocationValid () const
{
  if (!perception_slot_valid_)
    return false;
  if (m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
      !m_perceptionClaimPrepared)
    return IsPerceptionBlockAvailable (perception_slot_num_, perception_slot_count_);
  return IsLocalPerceptionResourceValid ();
}

void
TdmaSatmac::AbandonPerceptionClaim ()
{
  //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " abandon slot=" << perception_slot_num_ << " frame=" << m_frame_len << std::endl;
  // 未写入声明的候选让步，不属于已声明资源冲突，可直接重新选块
  if (m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
      !m_perceptionClaimPrepared && !m_perceptionAdvertised)
    m_perceptionRetryAt = Simulator::Now ();
  else
    BackoffPerceptionRequest ();
  ClearLocalPerceptionResourceMark ();
  perception_slot_num_ = -1;
  perception_slot_count_ = 0;
  perception_slot_valid_ = false;
  perception_idle_frame_count_ = 0;
}

void
TdmaSatmac::RefreshPerceptionRequestFrame ()
{
  // 帧长变化只更新报文版本；有效申请保留首次通告和确认进度。
  if (m_perceptionResourceState != PerceptionResourceState::REQUESTING ||
      m_frame_len == m_perceptionRequestFrame || !IsPerceptionAllocationValid ())
    return;
  m_perceptionRequestFrame = m_frame_len;
  ++m_perceptionGeneration; // 拦截仍在等待发送的旧FI，不清除当前占用。
}

void
TdmaSatmac::PreparePerceptionClaim ()
{
  // 此处已合并FI并完成本次BS调整。
  if (m_perceptionResourceState != PerceptionResourceState::REQUESTING)
    return;
  if (node_state_ != NODE_WORK_FI && node_state_ != NODE_WORK_ADJ)
    {
      AbandonPerceptionClaim ();
      return;
    }
  if (!IsPerceptionAllocationValid ())
    {
      const bool unannouncedCandidate = !m_perceptionClaimPrepared && !m_perceptionAdvertised;
      AbandonPerceptionClaim ();
      if (!unannouncedCandidate)
        return;
      // 此处已合并邻居FI：在当前BS最多重选一次，成功则用本次FI声明。
      UpdateLocalPerceptionSlot ();
      if (m_perceptionResourceState != PerceptionResourceState::REQUESTING ||
          !IsPerceptionAllocationValid ())
        return;
    }
  // 本次BS可能刚调整帧长，必须在已声明的提前返回之前同步。
  RefreshPerceptionRequestFrame ();
  if (m_perceptionClaimPrepared)
    return;
  m_perceptionClaimPrepared = true;
  MarkLocalPerceptionResourceSlot ();
}

void
TdmaSatmac::CheckPerceptionAdmission ()
{
  // 调用点位于自己的BS、FI合并之后；只能在首次通告之后的另一个时隙确认。
  // 按绝对时隙比较，避免同一BS内重复调用提前确认，也不因扩帧重新等待一帧。
  if (m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
      m_perceptionAdvertised && m_frame_len == m_perceptionRequestFrame &&
      (node_state_ == NODE_WORK_FI || node_state_ == NODE_WORK_ADJ) &&
      IsLocalPerceptionResourceValid () &&
      Simulator::Now ().GetTimeStep () / GetSlotTime ().GetTimeStep () >
          m_perceptionAdvertisedAt.GetTimeStep () / GetSlotTime ().GetTimeStep ())
    {
      //std::cerr << "TRACE t=" << Simulator::Now().GetMicroSeconds() << " sti=" << global_sti << " confirm slot=" << perception_slot_num_ << " frame=" << m_frame_len << std::endl;
      m_perceptionResourceState = PerceptionResourceState::RESERVED;
    }
}

void TdmaSatmac::generate_send_FI_packet(){
  PreparePerceptionClaim ();
  CheckPerceptionAdmission ();
  CheckPerceptionMoveAdmission ();
  PreparePerceptionMove ();
  const uint64_t perceptionGeneration = m_perceptionGeneration;
  const int perceptionFrame = m_frame_len;
  const bool perceptionClaim = m_perceptionClaimPrepared;
	g_generateSendFiPacketCount++;
#ifdef PRINT_SLOT_STATUS

	std::cout<<"Time "<<Simulator::Now().GetMicroSeconds()<<" I'm node "<<global_sti<<" in slot "<<slot_count_<<
			", I send an FI, loc:" << (this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().x << ", " <<
			(this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().y <<
			" channel util: " << get_channel_utilization() <<std::endl;

//	if(global_sti == 9) {
//		double t = get_channel_utilization() ;
//		std::cout<< t << std::endl;
//		std::cout<< std::endl;
//		std::cout<< std::endl;
//	}
#endif
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
	Ptr<Packet> p = Create<Packet> ();
	// FiHeader构造时即编码到自身缓冲区，不修改也不持有本地表指针。
	satmac::FiHeader fihdr(m_frame_len, global_sti, fi_local_);
	for (int i = 0; i < m_frame_len; ++i)
	  {
	    if (fi_local_[i].sti == global_sti)
	      {
	        fi_local_[i].count_2hop = 1;
	        fi_local_[i].count_3hop = 1;
	      }
	    else
	      {
	        fi_local_[i].c3hop_flag = 0;
	        fi_local_[i].count_2hop = 0;
	        fi_local_[i].count_3hop = 0;
	      }
	  }
	p->AddHeader (fihdr);
	WifiMacHeader wifihdr;
	wifihdr.SetNoMoreFragments();
	wifihdr.SetType (WIFI_MAC_SATMAC);
	wifihdr.SetAddr1 (Mac48Address::GetBroadcast());
	wifihdr.SetAddr2 (GetAddress ());
	wifihdr.SetAddr3 (m_low->GetAddress ());
	wifihdr.SetDsFrom ();
	wifihdr.SetDsNotTo ();

	RefreshRunConfig ();
	if(slotgroup_ena)
	{
		g_slotGroupEnabledAtFiCount++;
		sg_opration(p);
	}
	else
	{
		g_slotGroupDisabledAtFiCount++;
	}

	Time packetTransmissionTime = CalculateTxTime (p, wifihdr);
	// Preserve the FI-to-data protection interval used by the original
	// WifiMacLow implementation.  Without it, a data MPDU can reach a receiver
	// while a same-slot FI is still completing reception/preamble processing.
	m_fiToDataDelay = packetTransmissionTime + NanoSeconds (3200);
	NS_ASSERT_MSG(m_fiToDataDelay < MicroSeconds (m_slotTime),
	              "FATAL: cannot transmit FI and protection interval.");
	m_slotRemainTime = m_slotTime - m_fiToDataDelay.GetMicroSeconds ();

	NS_LOG_DEBUG ("FI TransmissionTime(microSeconds): " << packetTransmissionTime.GetMicroSeconds () << "usec");

	if (!m_wifiDownCallback.IsNull ())
	{
		m_lastpktUsedTime = packetTransmissionTime.GetMicroSeconds ();
		SendFiDown (p, wifihdr, perceptionGeneration, perceptionFrame, perceptionClaim);
	}
	else
	{
		Simulator::Schedule (packetTransmissionTime, &TdmaSatmac::SendFiDown, this, p, wifihdr, perceptionGeneration, perceptionFrame, perceptionClaim);
	}

	send_fi_count_++;
}

void TdmaSatmac::WaitWifiState()
{
	if (m_transmissionListener->isTxok())
//	if (!(this->getWifiPhy()->IsStateTx ()) && !(this->getWifiPhy()->IsStateSwitching ()))
	{
		m_transmissionListener->setTxok(false);
		switch (this->node_state_)
		{
		case NODE_WORK_FI:
		case NODE_WORK_ADJ:
			StartTransmission(m_slotRemainTime);
			break;
		default: break;
		}
	} else {
		m_slotRemainTime -= 50;
		Simulator::Schedule (MicroSeconds(50), &TdmaSatmac::WaitWifiState, this);
	}
}

  void 
  TdmaSatmac::SendSgiDown(Ptr<Packet> packet, WifiMacHeader header)
  {
        if (!m_wifiDownCallback.IsNull ())
        {
            if (!m_wifiDownCallback (packet, header))
              {
                NS_LOG_WARN ("TDMA SGI transmission was rejected by the Wi-Fi MAC");
              }
            return;
        }
		m_low->StartTransmission (packet, &header);
  }


void
TdmaSatmac::SendFiDown (Ptr<Packet> packet, WifiMacHeader header,
                        uint64_t perceptionGeneration, int perceptionFrame, bool perceptionClaim)
{
  if (m_perceptionMoveStartSlot >= 0 && !IsPerceptionMoveValid ())
    ClearPerceptionMove ();
  // 延迟发送期间候选可能已被撤销，不能把旧占用声明重新广播出去。
  if (perceptionClaim && (perceptionGeneration != m_perceptionGeneration ||
      perceptionFrame != m_frame_len || !IsLocalPerceptionResourceValid ()))
    {
      NotifyTxDrop (packet);
      return;
    }
  bool transmitted = true;
  if (!m_wifiDownCallback.IsNull ())
    {
      transmitted = m_wifiDownCallback (packet, header);
    }
  else
    {
      m_low->StartTransmission (packet, &header);
    }

  if (!transmitted)
    {
      if (m_perceptionMovePrepared && !m_perceptionMoveAdvertised)
        ClearPerceptionMove ();
      if (perceptionClaim && perceptionGeneration == m_perceptionGeneration &&
          m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
          !m_perceptionAdvertised)
        AbandonPerceptionClaim ();
      NS_LOG_WARN ("TDMA FI transmission was rejected by the Wi-Fi MAC");
      NotifyTxDrop (packet);
      return;
    }

  if (m_perceptionMovePrepared && !m_perceptionMoveAdvertised &&
      perceptionClaim && perceptionGeneration == m_perceptionGeneration &&
      perceptionFrame == m_frame_len && IsPerceptionMoveValid ())
    {
      m_perceptionMoveAdvertised = true;
      m_perceptionMoveAdvertisedAt = Simulator::Now ();
    }
  // 仅当前申请对应的FI被发送接口接受，才开始反馈等待。
  if (m_perceptionResourceState == PerceptionResourceState::REQUESTING &&
      perceptionClaim && !m_perceptionAdvertised && perceptionGeneration == m_perceptionGeneration &&
      perceptionFrame == m_perceptionRequestFrame && IsLocalPerceptionResourceValid ())
    {
      m_perceptionAdvertised = true;
      m_perceptionAdvertisedAt = Simulator::Now ();
    }
  NotifyTx (packet);
  switch (this->node_state_)
    {
    case NODE_WORK_FI:
    case NODE_WORK_ADJ:
      if (!m_wifiDownCallback.IsNull ())
        {
          Simulator::Schedule (m_fiToDataDelay,
                               &TdmaSatmac::StartTransmission,
                               this,
                               m_slotRemainTime);
        }
      else
        {
          StartTransmission (m_slotRemainTime);
        }
      break;
    default:
      break;
    }
}

void
TdmaSatmac::StartTransmission (uint64_t transmissionTimeUs)
{
  NS_LOG_DEBUG (transmissionTimeUs << " usec");

  Time totalTransmissionSlot = MicroSeconds (transmissionTimeUs);
  if (m_queue->IsEmpty ())
    {
      //if (HasPendingPerceptionRequest ())
      //  {
      //    ExecutePendingPerceptionRequest ();
      //    return;
      //  }

      //NS_LOG_DEBUG ("queue empty");
      return;
    }

  //printf("Time: %ld  ", Simulator::Now().GetMicroSeconds());
  //printf("I'm node %d, I start send data pkt\n",global_sti);

  WifiMacHeader header;
  Ptr<const Packet> peekPacket = m_queue->PeekForTdmaTransmission (&header);

  Time packetTransmissionTime = CalculateTxTime (peekPacket, header);
  m_lastpktUsedTime = packetTransmissionTime.GetMicroSeconds();
  NS_LOG_DEBUG ("Packet TransmissionTime(microSeconds): " << packetTransmissionTime.GetMicroSeconds () << "usec");

  if (!m_wifiDownCallback.IsNull ())
    {
      if (m_slotRemainTime >= packetTransmissionTime.GetMicroSeconds ())
        {
          m_slotRemainTime -= packetTransmissionTime.GetMicroSeconds ();
          SendPacketDown (MicroSeconds (m_slotRemainTime));
        }
      else
        {
          BsmTimeTag tag;
          if (peekPacket->PeekPacketTag (tag))
            {
              uint32_t delta = Simulator::Now ().GetMicroSeconds () - tag.getSendingTimeUs ();
              if (delta > 100000)
                {
                  m_queue->DequeueForTdmaTransmission (&header);
                }
            }
          NS_LOG_DEBUG ("Packet takes more time to transmit than the slot allotted. Will send in next slot");
        }
    }
  else if (packetTransmissionTime < totalTransmissionSlot)
    {
      totalTransmissionSlot -= packetTransmissionTime;
      m_slotRemainTime -= packetTransmissionTime.GetMicroSeconds ();
      Simulator::Schedule (packetTransmissionTime, &TdmaSatmac::SendPacketDown, this,totalTransmissionSlot);
    }
  else
    {
      NS_LOG_DEBUG ("Packet takes more time to transmit than the slot allotted. Will send in next slot");
    }
}



void
TdmaSatmac::SendPacketDown (Time remainingTime)
{
  WifiMacHeader header;
  Ptr<const Packet> packet = m_queue->PeekForTdmaTransmission (&header);
  NS_ASSERT_MSG (packet, "TDMA queue became empty before transmission");
  //std::cout<<this->getNodePtr()->GetId()<<" Time:  "<<Simulator::Now().GetMicroSeconds()<<std::endl;
  if (!m_wifiDownCallback.IsNull ())
    {
      header.SetDuration (MicroSeconds (m_lastpktUsedTime));
      if (!m_wifiDownCallback (packet->Copy (), header))
        {
          NS_LOG_WARN ("TDMA data transmission was rejected by the Wi-Fi MAC; "
                       "keeping the packet for the next owned slot");
          return;
        }
    }
  else
    {
      m_low->StartTransmission (packet, &header);
    }

  WifiMacHeader dequeuedHeader;
  Ptr<const Packet> dequeuedPacket =
    m_queue->DequeueForTdmaTransmission (&dequeuedHeader);
  NS_ASSERT_MSG (dequeuedPacket == packet,
                 "TDMA queue head changed while starting a transmission");
//  TxQueueStart (0);
  NotifyTx (packet);
//  TxQueueStart (0);
  if (!m_wifiDownCallback.IsNull ())
    {
      Simulator::Schedule (MicroSeconds (m_lastpktUsedTime),
                           &TdmaSatmac::StartTransmission,
                           this,
                           remainingTime.GetMicroSeconds ());
    }
  else
    {
      StartTransmission (remainingTime.GetMicroSeconds ());
    }
}

double TdmaSatmac::get_channel_utilization()
{
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
	int count = 0;
	for(int i=0 ; i < m_frame_len; i++){
		if(fi_local_[i].busy != SLOT_FREE) {
			count++;
		}
	}

    // Calculate the maximum consecutive free slots for each slot group
    for (int i = 0; i < m_frame_len / slot_group_length; i++)
    {
        if (m_sg_info[i].geohash != -1 && m_sg_info[i].sg_busy != SLOT_GROUP_FREE && m_sg_info[i].t_valid > 0)
        {
            int max_consecutive_free = 0;
            int current_consecutive_free = 0;

            // Iterate over each slot in the slot group
            for (int j = i * slot_group_length; j < (i + 1) * slot_group_length; j++)
            {
                if (IsSlotFreeForSlotGroup (j))
                {
                    current_consecutive_free++;
                    if (current_consecutive_free > max_consecutive_free)
                    {
                        max_consecutive_free = current_consecutive_free;
                    }
                }
                else
                {
                    current_consecutive_free = 0;
                }
            }
            // Add the maximum consecutive free slots to the count
            count += max_consecutive_free;
        }
    }

	return ((double)count)/((double)m_frame_len);
}

int getdir(Vector cur, Vector last)
{
	double deltax = cur.x - last.x;
	double deltay = cur.y - last.y;
	if (deltax < 1.0 || deltax > -1.0) {
		if (deltay>0) return 1;
		else return 0;
	} else {
		if (deltax>0) return 1;
		else return 0;
	}
	return 1;
}

void
TdmaSatmac::slotHandler ()
{
  NS_LOG_FUNCTION_NOARGS ();
  g_slotHandlerEnterCount++;
  uintptr_t thisPtr = reinterpret_cast<uintptr_t> (this);
  if (g_firstSlotHandlerPtr == 0)
    {
      g_firstSlotHandlerPtr = thisPtr;
    }
  if (g_firstSlotgroupHandlerPtr != 0 && g_firstSlotgroupHandlerPtr != thisPtr)
    {
      g_slotHandlerPtrMismatchCount++;
    }
  // if(this->getNodePtr()->GetId() == 0)
  // {
  //   return;
  // }
  slot_tag *fi_collection = this->collected_fi_->slot_describe;
  // Restart timer for next slot.
  total_slot_count_ = total_slot_count_+1;
  slot_count_ = total_slot_count_ %  m_frame_len;
  Simulator::Schedule (GetSlotTime(), &TdmaSatmac::slotHandler, this);

  //std::cout<<"slot_count_"<<slot_count_<<std::endl;

//  for(int i = 0;i < m_frame_len; i++)
//  {
//	  std::cout<<"slot "<<i<<" node "<<fi_collection[i].sti-1<<std::endl;
//  }

//  std::cout<<"Start time:" << Simulator::Now().GetMicroSeconds() << std::endl;

  if (vemac_mode_ == 1 && location_initialed_ == false) {
		Mobility_ = m_nodePtr->GetObject<MobilityModel> ();
		location_initialed_ = true;
		curr_location_ = Mobility_->GetPosition();
		last_location_ = curr_location_;
		return;
  		//Vector dir = model->GetVelocity();

		//printf("%f, %f, %f, %d\n", current_loc.x, current_loc.y, current_loc.z, direction_);
  }

  if (vemac_mode_ == 1 && direction_initialed_ == false)
  {
	    curr_location_ = m_nodePtr->GetObject<MobilityModel> ()->GetPosition();
		if (curr_location_.x == last_location_.x && curr_location_.y == last_location_.y) {


			  synthesize_fi_list();
			  this->fade_received_fi_list(1);
			return;
		}
		direction_initialed_ = true;
		direction_ = getdir(curr_location_, last_location_);
		last_location_ = curr_location_;
  }
  m_slotRemainTime = m_slotTime;

  slot_state_ = BEGINING;

  this->fade_received_fi_list(1);
  UpdateLocalPerceptionSlot ();
  TryExecuteLocalPerceptionSlot ();
/*
  if(this->enable == 0){
	  double x,y,z;
	  ((CMUTrace *)this->downtarget_)->getPosition(&x,&y,&z);
	  if(z == 0){
		  this->enable = 1;
		  slot_num_ = (slot_count_+1)% m_frame_len; //slot_num_初始化为当前的下一个时隙。
	  }
  }
  else if(this->enable == 1){
	  double x,y,z;
	  ((CMUTrace *)this->downtarget_)->getPosition(&x,&y,&z);
	  if(z > 0 ){
		  this->enable = 0;
		  //slot_num_ = (slot_count_+1)% m_frame_len;
	  }
  }
*/

//  if(this->enable == 0){
//	  return;
//  }

  if (Simulator::Now().GetMilliSeconds() - last_log_time_.GetMilliSeconds() >= 1000) {
	  last_log_time_ = Simulator::Now();

	  /**
	   * LPF
	   */
	  double x = (this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().x;
	  double y = (this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().y;
      //std::ofstream out (m_traceOutFile, std::ios::app);
      //*m_log_lpf_stream->GetStream()
//	  out << "m "<<(Simulator::Now ()).GetMilliSeconds ()<<" t["<<slot_num_<<"] _"<<global_sti<<
//	  	"_ LPF "<<waiting_frame_count<<" "<<request_fail_times<<" "<<collision_count_<<" "<<
//	  	frame_count_<<" "<<continuous_work_fi_max_<<" "<<adj_count_success_<<" "<<
//	  	adj_count_total_<<" "<<send_fi_count_<<" "<<recv_fi_count_<<" "<<
//	  	no_avalible_count_<<" "<<slot_num_<<" "<<m_frame_len<<" "<<localmerge_collision_count_
//		<<" "<<"x:" << x <<" "<<"y"<< y <<" "<<get_channel_utilization()<<std::endl;

	uint32_t numNodes = NodeList::GetNNodes();
	// 获取 run_num
      int run_num = RunNumber::GetInstance().GetRunNum();
	  std::string channel_file =  "channel_utilization_run" + std::to_string(run_num) + ".txt";

      //std::ofstream out (m_channel_utilization_OutFile, std::ios::app);
	  std::ofstream out (channel_file, std::ios::app);
	  
      out << get_channel_utilization() <<std::endl;

	  out.close ();
  }

  NS_ASSERT_MSG (slot_num_ <= m_frame_len, "FATAL! slot_num_ > m_frame_len" << this->GetGlobalSti());

  if (slot_count_ == slot_num_){
	  frame_count_++;
	  if (m_start_delay_frames > 0) {
		  --m_start_delay_frames;
		  return;
	  }
	  //std::cout<<this->getNodePtr()->GetId()<<std::endl;

	  if (vemac_mode_ == 1 ) {

	  		curr_location_ = m_nodePtr->GetObject<MobilityModel> ()->GetPosition();
	  		//Vector dir = model->GetVelocity();
	  		direction_ = getdir(curr_location_, last_location_);
	  		last_location_ = curr_location_;
			//printf("%f, %f, %f, %d\n", current_loc.x, current_loc.y, current_loc.z, direction_);
	  }

	  switch (node_state_) {
	  case NODE_INIT:// the first whole slot of a newly initialized node, it begin to listen
		  node_state_ = NODE_LISTEN;
		  waiting_frame_count =0;
		  request_fail_times = 0;
		  collision_count_ = 0;
		  continuous_work_fi_ = 0;
		  continuous_work_fi_max_ = 0;
		  adj_count_success_ = 0;
		  adj_count_total_ = 0;
		  last_log_time_ = Simulator::Now();
		  no_avalible_count_ = 0;
			  // Stagger only the initial BCH acquisition by 0--10 complete frames.
			  // The node remains in LISTEN and continues collecting FI during this
			  // backoff; the common TDMA slot grid and steady-state logic are unchanged.
			  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 10);
		  return;
	  case NODE_LISTEN:
		  g_nodeListenStateCount++;
		  waiting_frame_count++;

		  if (backoff_frame_num_) {
//			  printf("%d : %d\n",global_sti,backoff_frame_num_);
			  backoff_frame_num_--;
			  return;
		  }

		  //根据自己的fi-local，决定自己要申请的slot，修改自己的slot_num_
		  this->clear_FI(this->collected_fi_); //初始化
		  fi_collection = this->collected_fi_->slot_describe;
		  synthesize_fi_list();
		  slot_num_ = determine_BCH(0);
		  if(slot_num_ < 0){
			  node_state_ = NODE_LISTEN;
			  slot_num_ = slot_count_;
			  no_avalible_count_++;
			  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 20);
#ifdef PRINT_SLOT_STATUS
				printf("I'm node %d, in slot %d, NODE_LISTEN and I cannot choose a BCH!!\n", global_sti, slot_count_);
#endif
			  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_LISTEN and I cannot choose a BCH!!");

			  return;
		  }
#ifdef PRINT_SLOT_STATUS
			printf("I'm node %d, in slot %d, NODE_LISTEN, choose: %d\n", global_sti, slot_count_, slot_num_);
#endif
		  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_LISTEN, choose: "<<slot_num_);

		  //如果正好决定的时隙就是本时隙，那么直接发送
		  if(slot_num_== slot_count_){
			  fi_collection[slot_count_].busy = SLOT_1HOP;
			  fi_collection[slot_count_].sti = global_sti;
			  fi_collection[slot_count_].count_2hop = 1;
			  fi_collection[slot_count_].count_3hop = 1;
			  fi_collection[slot_count_].psf = 0;
			  generate_send_FI_packet(); //必须在BCH状态设置完之后调用。
			  node_state_ = NODE_REQUEST;
			  return;
		  }
		  else{//否则等待发送时隙
			  node_state_ = NODE_WAIT_REQUEST;
			  return;
		  }
		  break;
	  case NODE_WAIT_REQUEST:
		  g_nodeWaitRequestStateCount++;

		  waiting_frame_count++;
		  if (!slot_memory_) {
			  this->clear_others_slot_status();
			  fi_collection = this->collected_fi_->slot_describe;
		  }
		  synthesize_fi_list();
		  if((fi_collection[slot_count_].sti == global_sti && fi_collection[slot_count_].busy == SLOT_1HOP)
				  || fi_collection[slot_count_].sti == 0) {
			  fi_collection[slot_count_].busy = SLOT_1HOP;
			  fi_collection[slot_count_].sti = global_sti;
				  fi_collection[slot_count_].count_2hop = 1;
				  fi_collection[slot_count_].count_3hop = 1;
				  fi_collection[slot_count_].psf = 0;
				  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;
				  generate_send_FI_packet();
			  node_state_ = NODE_REQUEST;
			  return;
		  } else {
			  if (fi_collection[slot_count_].sti == global_sti) {
				  fi_collection[slot_count_].busy = SLOT_FREE;
				  fi_collection[slot_count_].sti = 0;
				  fi_collection[slot_count_].count_2hop = 0;
					  fi_collection[slot_count_].count_3hop = 0;
					  fi_collection[slot_count_].psf = 0;
					  fi_collection[slot_count_].locker = 1;
					  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_NONE;
				  }
			  request_fail_times++;


			  slot_num_ = determine_BCH(0);
			  if(slot_num_ < 0 || slot_num_== slot_count_){
				  node_state_ = NODE_LISTEN;
				  no_avalible_count_ ++;
				  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 20);
				  slot_num_ = slot_count_;
				  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_WAIT_REQUEST and I cannot choose a BCH!!");
#ifdef PRINT_SLOT_STATUS
					printf("I'm node %d, in slot %d, NODE_WAIT_REQUEST and I cannot choose a BCH!!\n", global_sti, slot_count_);
#endif
				  return;
			  }
#ifdef PRINT_SLOT_STATUS
				printf("I'm node %d, in slot %d, NODE_WAIT_REQUEST and current bch is unvalid, choose: %d\n", global_sti, slot_count_, slot_num_);
#endif
			  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_WAIT_REQUEST and current bch is unvalid, choose: "<<slot_num_);
			  node_state_ = NODE_WAIT_REQUEST;
			  return;
		  }
		  break;
	  case NODE_REQUEST:// or node_state_ = NODE_WORK;;
		  g_nodeRequestStateCount++;
		  if (!slot_memory_) {
			  this->clear_others_slot_status();
			  fi_collection = this->collected_fi_->slot_describe;
		  }
		  synthesize_fi_list();
		  if((fi_collection[slot_count_].sti == global_sti && fi_collection[slot_count_].busy == SLOT_1HOP)
				  || fi_collection[slot_count_].sti == 0) {

			  node_state_ = NODE_WORK_FI;

			  generate_send_FI_packet();
		  } else {
			  waiting_frame_count++;
			  if (fi_collection[slot_count_].sti == global_sti) {
				  fi_collection[slot_count_].busy = SLOT_FREE;
				  fi_collection[slot_count_].sti = 0;
				  fi_collection[slot_count_].count_2hop = 0;
				  fi_collection[slot_count_].count_3hop = 0;
				  fi_collection[slot_count_].psf = 0;
				  fi_collection[slot_count_].locker = 1;
				  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_NONE;
			  }

			  request_fail_times++;

			  slot_num_ = determine_BCH(0);
			  if(slot_num_ < 0 || slot_num_== slot_count_){
				  node_state_ = NODE_LISTEN;
				  no_avalible_count_ ++;
				  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 20);
				  slot_num_ = slot_count_;
#ifdef PRINT_SLOT_STATUS
					printf("I'm node %d, in slot %d, NODE_REQUEST and I cannot choose a BCH!!\n", global_sti, slot_count_);
#endif
				  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_REQUEST and I cannot choose a BCH!!");
				  return;
			  }
#ifdef PRINT_SLOT_STATUS
				printf("I'm node %d, in slot %d, NODE_REQUEST and current bch is unvalid, choose: %d\n", global_sti, slot_count_, slot_num_);
#endif
			  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_REQUEST and current bch is unvalid, choose: "<<slot_num_);
			  node_state_ = NODE_WAIT_REQUEST;
			  return;
		  }
		  break;
	  case NODE_WORK_FI:
		  g_nodeWorkFiStateCount++;
		  if (!slot_memory_) {
			  this->clear_others_slot_status();
			  fi_collection = this->collected_fi_->slot_describe;
		  }
		  synthesize_fi_list();

		  if((fi_collection[slot_count_].sti == global_sti && fi_collection[slot_count_].busy == SLOT_1HOP)
				  || fi_collection[slot_count_].sti == 0)//BCH可用
		  {
			  continuous_work_fi_ ++;
			  continuous_work_fi_max_ = (continuous_work_fi_max_ > continuous_work_fi_)?continuous_work_fi_max_:continuous_work_fi_;
              // 原有通信调整优先；否则尝试腾出完整的五槽感知组。
              // 局部候选每次重新初始化，避免失败后沿用旧候选。
              int candidate = -1;
              if (adjust_is_needed(slot_num_))
                candidate = determine_BCH(1);
              else
                candidate = adj_BCH_PerceptionSg();

              if (candidate >= 0)
                {
                  slot_adj_candidate_ = candidate;
                  NS_LOG_DEBUG("I'm node " << global_sti
                               << ", BS adjustment candidate: " << candidate);
					  if (adj_single_slot_ena_) {
						  node_state_ = NODE_WORK_FI;
						  adj_count_success_++;
						  slot_num_ = slot_adj_candidate_;
						  fi_collection[slot_count_].busy = SLOT_FREE;
						  fi_collection[slot_count_].sti = 0;
						  fi_collection[slot_count_].count_2hop = 0;
							  fi_collection[slot_count_].count_3hop = 0;
							  fi_collection[slot_count_].psf = 0;
							  fi_collection[slot_count_].locker = 0;
							  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_NONE;

							  fi_collection[slot_num_].busy = SLOT_1HOP;
							  fi_collection[slot_num_].sti = global_sti;
							  fi_collection[slot_num_].count_2hop = 1;
							  fi_collection[slot_num_].count_3hop = 1;
							  fi_collection[slot_num_].psf = 0;
							  fi_collection[slot_num_].resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;
						  } else {
						  node_state_ = NODE_WORK_ADJ;
						  adj_count_total_++;
						  fi_collection[slot_adj_candidate_].busy = SLOT_1HOP;
						  fi_collection[slot_adj_candidate_].sti = global_sti;
							  fi_collection[slot_adj_candidate_].count_2hop = 1;
							  fi_collection[slot_adj_candidate_].count_3hop = 1;
							  fi_collection[slot_adj_candidate_].psf = 0;
							  fi_collection[slot_adj_candidate_].resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;
						  }
			  } else
				  adjFrameLen();
			  generate_send_FI_packet();

			  m_BCHTrace();

			  if (random_bch_if_single_switch_ && isSingle()) {
				  if (bch_slot_lock_-- == 0) {
					  slot_num_ = determine_BCH(0);
					  fi_collection[slot_count_].busy = SLOT_FREE;
					  fi_collection[slot_count_].sti = 0;
					  fi_collection[slot_count_].count_2hop = 0;
						  fi_collection[slot_count_].count_3hop = 0;
						  fi_collection[slot_count_].psf = 0;
						  fi_collection[slot_count_].locker = 1;
						  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_NONE;

						  fi_collection[slot_num_].busy = SLOT_1HOP;
						  fi_collection[slot_num_].sti = global_sti;
						  fi_collection[slot_num_].count_2hop = 1;
						  fi_collection[slot_num_].count_3hop = 1;
						  fi_collection[slot_num_].psf = 0;
						  fi_collection[slot_num_].resource_demand_type = RESOURCE_DEMAND_COMMUNICATION;

						  bch_slot_lock_ = 5;
				  }
			  } else
				  bch_slot_lock_ = 5;

		  } else {
			  continuous_work_fi_ = 0;
			  if (fi_collection[slot_count_].sti == global_sti) {
				  fi_collection[slot_count_].busy = SLOT_FREE;
				  fi_collection[slot_count_].sti = 0;
				  fi_collection[slot_count_].count_2hop = 0;
				  fi_collection[slot_count_].count_3hop = 0;
				  fi_collection[slot_count_].psf = 0;
				  fi_collection[slot_count_].locker = 1;
				  fi_collection[slot_count_].resource_demand_type = RESOURCE_DEMAND_NONE;
			  }

			  collision_count_++;

			  slot_num_ = determine_BCH(0);
			  if(slot_num_ < 0 || slot_num_== slot_count_){
				  node_state_ = NODE_LISTEN;
				  slot_num_ = slot_count_;
				  no_avalible_count_ ++;
				  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 20);
				  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_WORK_FI and I cannot choose a BCH!!");
				  return;
			  }

			  NS_LOG_DEBUG("I'm node "<<global_sti<<", in slot "<<slot_count_<<", NODE_WORK_FI and current bch is unvalid, choose: "<<slot_num_);
			  node_state_ = NODE_WAIT_REQUEST;
			  return;
		  }
		  break;
	  case NODE_WORK_ADJ:
		  if (!slot_memory_) {
			  this->clear_others_slot_status();
			  fi_collection = this->collected_fi_->slot_describe;
		  }
		  synthesize_fi_list();
		  if((fi_collection[slot_count_].sti == global_sti && fi_collection[slot_count_].busy == SLOT_1HOP)
				  || fi_collection[slot_count_].sti == 0)//BCH依然可用
		  {
			  if ((fi_collection[slot_count_].count_3hop >= fi_collection[slot_adj_candidate_].count_3hop)
					  && ((fi_collection[slot_adj_candidate_].sti == global_sti && fi_collection[slot_adj_candidate_].busy == SLOT_1HOP)
							  || fi_collection[slot_adj_candidate_].sti == 0)) //ADJ时隙可用)
			  {
				  int oldbch = slot_num_;
				  node_state_ = NODE_WORK_FI;
				  slot_num_ = slot_adj_candidate_;
				  adj_count_success_++;
				  fi_collection[oldbch].busy = SLOT_FREE;
				  fi_collection[oldbch].sti = 0;
				  fi_collection[oldbch].count_2hop = 0;
					  fi_collection[oldbch].count_3hop = 0;
					  fi_collection[oldbch].psf = 0;
					  fi_collection[oldbch].locker = 1;
					  fi_collection[oldbch].resource_demand_type = RESOURCE_DEMAND_NONE;
				  } else {
					  node_state_ = NODE_WORK_FI;
					  fi_collection[slot_adj_candidate_].busy = SLOT_FREE;
					  fi_collection[slot_adj_candidate_].sti = 0;
					  fi_collection[slot_adj_candidate_].count_2hop = 0;
					  fi_collection[slot_adj_candidate_].count_3hop = 0;
					  fi_collection[slot_adj_candidate_].psf = 0;
					  fi_collection[slot_adj_candidate_].locker = 1;
					  fi_collection[slot_adj_candidate_].resource_demand_type = RESOURCE_DEMAND_NONE;
				  }

			  generate_send_FI_packet();
		  } else { //BCH已经不可用

			  if((fi_collection[slot_adj_candidate_].sti == global_sti && fi_collection[slot_adj_candidate_].busy == SLOT_1HOP)
					  || fi_collection[slot_adj_candidate_].sti == 0) { //ADJ时隙可用
				  node_state_ = NODE_WORK_FI;
				  adj_count_success_++;
				  slot_num_ = slot_adj_candidate_;
			  } else { //ADJ时隙不可用
				  collision_count_++;

				  if (fi_collection[slot_adj_candidate_].sti == global_sti) {
					  fi_collection[slot_adj_candidate_].busy = SLOT_FREE;
					  fi_collection[slot_adj_candidate_].sti = 0;
					  fi_collection[slot_adj_candidate_].count_2hop = 0;
						  fi_collection[slot_adj_candidate_].count_3hop = 0;
						  fi_collection[slot_adj_candidate_].psf = 0;
						  fi_collection[slot_adj_candidate_].locker = 1;
						  fi_collection[slot_adj_candidate_].resource_demand_type = RESOURCE_DEMAND_NONE;
					  }
				  slot_num_ = determine_BCH(0);
				  if(slot_num_ < 0 || slot_num_== slot_count_){
					  node_state_ = NODE_LISTEN;
					  slot_num_ = slot_count_;
					  no_avalible_count_ ++;
					  backoff_frame_num_ = m_uniformRandomVariable->GetInteger (0, 20);
					  return;
				  } else {
					  node_state_ = NODE_WAIT_REQUEST;
					  return;
				  }
			  }
		  }

		  slot_adj_candidate_ = -1; //
		  break;
	  }
  }

  return;

}

void TdmaSatmac::NotifyConflictDetected(Time conflictTime, Ptr<Node> conflictNode)
{
	int slotNumberInFrame = (conflictTime.GetMilliSeconds()) % (m_frame_len);
	slot_tag *fi_local_= this->collected_fi_->slot_describe;
	// std::cout<<"I am node: "<<this->GetGlobalSti()
	// 				<<" I use csma collision at slot "<< slotNumberInFrame
	// 				<<" txTime "<< conflictTime.GetMilliSeconds()
	// 				<<" m_slot_group "<< m_slot_group
	// 				<<" m_frame_len "<< m_frame_len
	// 				<<" fi_local_[slotNumberInFrame].busy="<< (int)fi_local_[slotNumberInFrame].busy
	// 				<<" fi_local_[slotNumberInFrame].sti= "<<fi_local_[slotNumberInFrame].sti
	// 				<<std::endl;

	fi_local_[slotNumberInFrame].busy = SLOT_COLLISION;
	fi_local_[slotNumberInFrame].life_time = this->GetSlotLife();
}

void TdmaSatmac::slotgroupHandler()
{
	g_slotGroupHandlerEnterCount++;
	if (g_firstSlotgroupHandlerPtr == 0)
	  {
	    g_firstSlotgroupHandlerPtr = reinterpret_cast<uintptr_t> (this);
	  }
	total_slot_group_count = total_slot_group_count + 1;
	slot_group_count = total_slot_group_count % (m_frame_len / slot_group_length);

	slotgroupHandlerEvent = Simulator::Schedule (GetSlotTime() * slot_group_length, &TdmaSatmac::slotgroupHandler, this);


//	std::cout<<"slot_count_ "<<slot_count_<<std::endl;
//	std::cout<<"slot_group_count= "<<slot_group_count<<std::endl;
//	std::cout<<"Time: "<<Simulator::Now().GetMilliSeconds()<<std::endl;
	if (slot_count_ == 0 && slot_group_count == 0) {
	    for (int i = 0; i < m_frame_len / slot_group_length; i++) {
	        if (m_sg_info[i].t_valid > 0 && --m_sg_info[i].t_valid == 0) {
	            m_sg_info[i].geohash = -1;
	            m_sg_info[i].sg_busy = SLOT_GROUP_FREE;

	            if (i == m_slot_group) {
	                m_slot_group = -1;
	            }
	        }
	    }
	}


//	  slot_tag *fi_local_= this->collected_fi_->slot_describe;
//	  for(int i = 0;i < m_frame_len; i++)
//	  {
//		  std::cout<<"slot "<<i<<" node "<<fi_local_[i].sti-1<<std::endl;
//	  }

    if(slot_group_count == m_slot_group)
    {
        // 找出最大连续空闲时隙的起点和终点
        int maxFreeSlots = 0;
        int currentFreeSlots = 0;
        int startSlot = -1;
        const int TOTAL_SLOTS_TO_CHECK = 4;

        for (uint32_t i = slot_count_; i < slot_count_ + TOTAL_SLOTS_TO_CHECK; ++i)
        {

            if (IsSlotFreeForSlotGroup (i))
            {
                currentFreeSlots++;
                if (currentFreeSlots > maxFreeSlots && currentFreeSlots >= 2)
                {
                    maxFreeSlots = currentFreeSlots;
                    startSlot = i - maxFreeSlots + 1;
                }
            }
            else
            {
                currentFreeSlots = 0;
            }
        }

       if(slot_count_ <= startSlot)
       {
    	   if(slot_count_ == startSlot)
    	   {
       	//    std::cout<<"Node: "<<this->GetGlobalSti()<<" Use Slot Group: "<<m_slot_group
       	// 		   <<" startSlot: "<<startSlot<<" endSlot: "<<endSlot<<" maxFreeSlots: "<<maxFreeSlots
		// 			   <<" Time "<<Simulator::Now().GetMicroSeconds()
		// 			   <<" slot_count_ "<<slot_count_
		// 			   <<" m_frame_len "<<m_frame_len<<std::endl;
               SlotGroupStart();
    	   }
    	   else
    	   {
    	       Time timeToStartSlot = GetSlotTime() * (startSlot - slot_count_);
			   if(timeToStartSlot.IsNegative()){
				std::cout<<"timeToStartSlot1="<<timeToStartSlot<<std::endl;
			   }
	       if (slotGroupOperationEvent.IsRunning())
	       {
	           Simulator::Cancel(slotGroupOperationEvent);
	       }
	       slotGroupOperationEvent = Simulator::Schedule(timeToStartSlot,
	                                                     &TdmaSatmac::ExecuteSlotGroupOperations,
	                                                     this);
    	   }

       }
    }
}

void TdmaSatmac::ExecuteSlotGroupOperations()
{
    SlotGroupStart();
}


void TdmaSatmac::SlotGroupStart()
{
    NS_LOG_FUNCTION(this << "Slot group start: " << slot_group_count);
    g_slotGroupStartCount++;
    NS_LOG_DEBUG ("[SlotGroupStart] node=" << this->getNodePtr ()->GetId ()
                  << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                  << " slot_group_count=" << slot_group_count
                  << " slot_count_=" << slot_count_);

    // This callback can have been scheduled a few slots earlier.  Do not let
    // an operation that became obsolete after an SG release/reselection open
    // a CSMA window for a group the node no longer owns.
    if (!slotgroup_ena || m_slot_group < 0 || slot_group_count != m_slot_group)
    {
        NS_LOG_DEBUG("Ignore obsolete slot-group start for node "
                     << this->getNodePtr()->GetId());
        return;
    }

    // TODO: 切至CSMA之前，再次检查本地信息
    // 检查当前的slot_count_是否等于startSlot
    int maxFreeSlots = 0;
    int currentFreeSlots = 0;
    int startSlot = -1;
    
    // 计算当前时隙组的结束边界
    int currentSlotGroupEnd = (slot_group_count + 1) * slot_group_length - 1;
    
    // 再次检查时隙的空闲状态，只检查当前时隙组内的时隙
    for (uint32_t i = slot_count_; i <= currentSlotGroupEnd; ++i)
    {
        if (IsSlotFreeForSlotGroup (i))
        {
            currentFreeSlots++;
            if (currentFreeSlots > maxFreeSlots && currentFreeSlots >= 2)
            {
                maxFreeSlots = currentFreeSlots;
                startSlot = i - maxFreeSlots + 1;
            }
        }
        else
        {
            currentFreeSlots = 0;
        }
    }

    // 如果当前时隙不等于startSlot，说明参数已变化
    if (slot_count_ != startSlot)
    {
        NS_LOG_INFO("时隙组参数已变化，重新调度整个时隙组操作");
        
        // 验证新的startSlot是否有效
        if (startSlot < slot_count_)
        {
            NS_LOG_WARN("新的startSlot已过期，取消本次时隙组操作");
            return;
        }
        
        // 重新调度整个时隙组操作，使用新的参数
        Time timeToStartSlot = GetSlotTime() * (startSlot - slot_count_);
		if(timeToStartSlot.IsNegative()){
			std::cout<<"timeToStartSlot2="<<timeToStartSlot<<std::endl;
		}
        if (slotGroupOperationEvent.IsRunning())
        {
            Simulator::Cancel(slotGroupOperationEvent);
        }
        slotGroupOperationEvent = Simulator::Schedule(timeToStartSlot,
                                                       &TdmaSatmac::ExecuteSlotGroupOperations,
                                                       this);
        return;
    }

    Ptr<MacLayerController> macCtrler = this->getNodePtr ()->GetObject<MacLayerController> ();
    if (macCtrler)
    {
        Ptr<WifiNetDevice> csma = DynamicCast<WifiNetDevice> (this->getNodePtr ()->GetDevice (1));
        NS_LOG_DEBUG ("[SlotGroupStart] switch-to-csma node=" << this->getNodePtr ()->GetId ()
                      << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                      << " csma=" << csma);
        /*std::cout << "[SWITCH-TO-CSMA] node=" << this->getNodePtr ()->GetId ()
					<< " now=" << Simulator::Now ().GetMilliSeconds ()
					<< "ms" << std::endl;*/
		macCtrler->SwitchToDevice (csma);
    }

	Time windowDuration = GetSlotTime() * (maxFreeSlots - 1) - NanoSeconds(1);
	if (windowDuration.IsNegative())
	{
		NS_LOG_WARN("Invalid slot-group window duration " << windowDuration);
		return;
	}

	// A CSMA window owns exactly one end event.  Cancelling the old event and
	// carrying a generation number also prevents a stale callback from a
	// previous window from switching the node back to TDMA.
	if (slotGroupEndEvent.IsRunning())
	{
		Simulator::Cancel(slotGroupEndEvent);
	}
	if (midSlotListeningEvent.IsRunning())
	{
		Simulator::Cancel(midSlotListeningEvent);
	}
	++slotGroupWindowGeneration;
	StartMidSlotListening();
	slotGroupEndEvent = Simulator::Schedule(windowDuration,
	                                        &TdmaSatmac::SlotGroupEnd,
	                                        this,
	                                        slotGroupWindowGeneration);
}

void TdmaSatmac::StartMidSlotListening()
{
    // 启动持续监听操作
    midSlotListeningEvent = Simulator::ScheduleNow(&TdmaSatmac::MidSlotListening, this);
}

void TdmaSatmac::MidSlotListening()
{
    NS_LOG_FUNCTION(this << "Mid slot listening: " << slot_group_count);

    // 在时隙组的中间时间进行持续操作
    //std::cout<<midSlotListeningEvent.IsRunning()<<std::endl;
    //std::cout << "Current simulation time: " << Simulator::Now().GetMicroSeconds() << " MicroSeconds" << std::endl;

    // 持续调度下一个监听操作（例如每 0.5 个时隙进行一次）
    midSlotListeningEvent = Simulator::Schedule(Seconds(GetSlotTime().GetDouble() * 1), &TdmaSatmac::MidSlotListening, this);
}

void TdmaSatmac::SlotGroupEnd(uint64_t windowGeneration)
{
    if (windowGeneration != slotGroupWindowGeneration)
    {
        NS_LOG_DEBUG("Ignore stale slot-group end event generation="
                     << windowGeneration << " current=" << slotGroupWindowGeneration);
        return;
    }
    NS_LOG_FUNCTION(this << "Slot group end: " << slot_group_count);
    //std::cout<<"SlotGroupEnd:"<<Simulator::Now().GetMilliSeconds()<<std::endl;
    // 停止中间时间的监听操作
    if (midSlotListeningEvent.IsRunning())
    {
        Simulator::Cancel(midSlotListeningEvent);
    }
    Ptr<MacLayerController> macCtrler = this->getNodePtr ()->GetObject<MacLayerController> ();
    if (macCtrler)
    {
        Ptr<WifiNetDevice> tdma = DynamicCast<WifiNetDevice> (this->getNodePtr ()->GetDevice (0));
		macCtrler->SwitchToDevice (tdma);
    }
}

int TdmaSatmac::GetGeohash()
{
	GeohashHelper& geohashHelper = GeohashHelper::GetInstance();
	double x = (this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().x;
	double y = (this->getNodePtr())->GetObject<MobilityModel> ()->GetPosition ().y;
	int geohash = geohashHelper.Encode(x, y);
	return geohash;
}

struct SlotGroupData {
    int sg_index;           // 时隙组索引
    int max_continuity;     // 最大连续空闲时隙数
    int total_free_slots;   // 总空闲时隙数

    SlotGroupData(int index, int continuity, int total)
        : sg_index(index), max_continuity(continuity), total_free_slots(total) {}
};

int TdmaSatmac::determine_SG()
{
    int chosen_sg = -1;
    std::array<slot_group_info, SLOT_GROUP_LENGTH> sgi_local_ = m_sg_info;
    std::list<SlotGroupData> sg_free_continuity;

//    // 首先查找相同 geohash 的时隙组
//    for(int i = 0; i < m_frame_len / slot_group_length; i++)
//    {
//        if(sgi_local_[i].geohash == this->GetGeohash())
//        {
// 			chosen_sg = i;
// 			return chosen_sg;
//        }
//    }

    // 初始化每个时隙组的信息
    for (int sg = 0; sg < m_frame_len / slot_group_length; sg++) {
        sg_free_continuity.push_back(SlotGroupData(sg, 0, 0));
    }

    // 统计每个时隙组中的空闲时隙数目和最大连续空闲时隙数
    for (int i = 0; i < m_frame_len; i++) {
        int sg_index = i / slot_group_length;
        if (IsSlotFreeForSlotGroup (i)) {
            auto it = std::next(sg_free_continuity.begin(), sg_index);
            it->total_free_slots++;
            int current_continuity = 1;

            while (i + 1 < m_frame_len &&
                   IsSlotFreeForSlotGroup (i + 1) &&
                   (i + 1) / slot_group_length == sg_index) {
                current_continuity++;
                i++;
            }

            if (current_continuity > it->max_continuity) {
                it->max_continuity = current_continuity;
            }
        }
    }

    // 选择好的时隙组并随机从中选择一个
    std::vector<SlotGroupData> candidate_sgs;
    for (auto& sg : sg_free_continuity) {
        if (sgi_local_[sg.sg_index].geohash == -1 && sg.max_continuity > 1)
        {
        	//td::cout<<sg.sg_index<<"  "<<sg.max_continuity<<std::endl;
            candidate_sgs.push_back(sg);
        }
    }

    // 对候选时隙组按最大连续空闲时隙数降序排序
    std::sort(candidate_sgs.begin(), candidate_sgs.end(), [](const SlotGroupData& a, const SlotGroupData& b) {
        return a.max_continuity > b.max_continuity;
    });

    // 从前几个优秀的候选中随机选择一个
    int top_n = std::min(5, static_cast<int>(candidate_sgs.size()));  // 选择前 top_n 个候选
    if (top_n > 0) {
        NS_ASSERT (m_uniformRandomVariable != 0);
        int randomIndex = m_uniformRandomVariable->GetInteger (0, top_n - 1);
        chosen_sg = candidate_sgs[randomIndex].sg_index;
    }

    return chosen_sg;
}

void TdmaSatmac::merge_sgi(SlotGroupTag recv_sgi_tag)
{
   int index = 0;
   int recv_frame_len = recv_sgi_tag.GetFrameLen();
   int recv_node_sti = recv_sgi_tag.GetGlobalSti();
   int recv_node_slotgroup = recv_sgi_tag.Get_MSlotGroup();
   std::array<slot_group_info, SLOT_GROUP_LENGTH>& sgi_local = m_sg_info;
   std::array<slot_group_info, SLOT_GROUP_LENGTH> sgi_append = recv_sgi_tag.GetSlotGroupInfo();
   slot_group_info recv_sgi;
   //TODO:merge_sgi
   //std::cout<<"node "<<this->getNodePtr()->GetId()<<" recv a sgi "<<std::endl;

   for(index = 0; index < (m_frame_len / slot_group_length); index++)
   {
       recv_sgi = sgi_append[index];
       if(m_slot_group < 0)
           break;
       if(index == (recv_frame_len / slot_group_length))
           break;
       // TODO:节点自己使用的时隙组
       if(sgi_local[index].sg_busy == SLOT_GROUP_MINE && m_slot_group == index)
       {
       	//收到信息的geohash和我不同
       	if(recv_sgi.geohash != sgi_local[index].geohash)
       	{
       		continue;
       	}
       }
   }

   // 遍历每一个时隙组
    for(index = 0; index < ((recv_frame_len > m_frame_len) ? recv_frame_len : m_frame_len) / slot_group_length; index++)
   {
       if(index == recv_frame_len / slot_group_length)
           break;

    //    if(index >= (m_frame_len / slot_group_length))
    //    {
    //        if(sgi_local[index].geohash != -1)
    //        {
    //        	// std::cout<<"m_frame_len= "<<m_frame_len
    //        	// 		<<" recv_frame_len= "<<recv_frame_len
	// 		// 			<<" index= "<<index
	// 		// 			<<"recv_node_slotgroup= "<<recv_node_slotgroup
    //        	// 		<<" sgi_local[index].geohash= "<<sgi_local[index].geohash<<std::endl;
    //             printf("merge_sgi: node %d Protocol ERROR!!\n", global_sti);
    //        }
    //    }

       recv_sgi = sgi_append[index];

       // 本节点的时隙组
       if(sgi_local[index].sg_busy == SLOT_GROUP_MINE && m_slot_group == index)
       {
           // 直接跳过，前面已经处理过
           continue;
       }
       //sgi发送者使用的时隙组
       else if(index == recv_node_slotgroup && index != m_slot_group)
       {
       	//sgi记录的和我不一样
       	if(sgi_local[index].geohash != recv_sgi.geohash)
       	{
       		if(sgi_local[index].geohash == -1)
       		{
       	        sgi_local[index].geohash = recv_sgi.geohash;
       	        sgi_local[index].t_valid = recv_sgi.t_valid;
       	        sgi_local[index].sg_busy = SLOT_GROUP_1HOP;
       		}
       		else if(sgi_local[index].t_valid < recv_sgi.t_valid)
       	    {
       	        sgi_local[index].geohash = recv_sgi.geohash;
       	        sgi_local[index].t_valid = recv_sgi.t_valid;
       	        sgi_local[index].sg_busy = SLOT_GROUP_1HOP;
       	    }
       	}
       	//sgi记录的和我一样
       	else if(sgi_local[index].geohash == recv_sgi.geohash)
       	{
       		if(sgi_local[index].geohash != -1 && sgi_local[index].sg_busy == SLOT_GROUP_2HOP)
       		{
       			sgi_local[index].sg_busy = SLOT_GROUP_1HOP;
       		}
       	}
       }
       //其他时隙组
       else if(index != m_slot_group && index != recv_node_slotgroup)
       {
       	//sgi记录的和我不一样
       	if(sgi_local[index].geohash != recv_sgi.geohash  && recv_sgi.sg_busy == SLOT_GROUP_1HOP)
       	{
       		if(sgi_local[index].t_valid < recv_sgi.t_valid)
       	    {
       	        sgi_local[index].geohash = recv_sgi.geohash;
       	        sgi_local[index].t_valid = recv_sgi.t_valid;
       	        sgi_local[index].sg_busy = SLOT_GROUP_2HOP;
       	    }
           	//空时隙组
       		else if(sgi_local[index].geohash == -1)
           	{
       	        sgi_local[index].geohash = recv_sgi.geohash;
       	        sgi_local[index].t_valid = recv_sgi.t_valid;
       	        sgi_local[index].sg_busy = SLOT_GROUP_2HOP;
           	}
       	}
       }
   }
}

void TdmaSatmac::CheckIsNeedSG()
{
    g_checkIsNeedSgCallCount++;
    uint32_t inspectedPackets = 0;
    isNeedSg = m_queue->HasAperiodicPacket(&inspectedPackets);
    if (isNeedSg)
    {
        g_checkIsNeedSgTrueCount++;
    }
    NS_LOG_DEBUG ("[CheckIsNeedSG] node=" << this->getNodePtr ()->GetId ()
                  << " nowUs=" << Simulator::Now ().GetMicroSeconds ()
                  << " inspected=" << inspectedPackets
                  << " queueSize=" << m_queue->GetSize ()
                  << " isNeedSg=" << isNeedSg);
}

double TdmaSatmac::get_available_slot_group_ratio()
 {
    int available_slot_groups = 0;
    int total_slot_groups = m_frame_len / slot_group_length; // 总时隙组数

    // 遍历每个时隙组
    for (int i = 0; i < total_slot_groups; i++) {
        bool has_consecutive_free_slots = false;

        // 检查当前时隙组内是否有两个或更多连续空闲时隙
        for (int j = i * slot_group_length; j < (i + 1) * slot_group_length - 1; j++) {
            if (IsSlotFreeForSlotGroup (j) &&
                IsSlotFreeForSlotGroup (j + 1)) {
                has_consecutive_free_slots = true;
                break;  // 一旦发现两个连续空闲时隙，跳出当前时隙组的检查
            }
        }

        // 如果当前时隙组存在两个连续空闲时隙，增加可用时隙组计数
        if (has_consecutive_free_slots) {
            available_slot_groups++;
        }
    }

    // 返回可用时隙组的比率
    if (total_slot_groups > 0) {
        return static_cast<double>(available_slot_groups) / total_slot_groups;
    } else {
        return 0.0;  // 如果没有时隙组，返回 0
    }
}


// 面向固定五槽感知组的BS整理：仅选择候选，由 NODE_WORK_FI 接入原有 BS 调整流程。
int
TdmaSatmac::adj_BCH_PerceptionSg()
{
  //const int groupSize = PERCEPTION_GROUP_SIZE;
  const int groupSize = 5;
  const int groupCount = m_frame_len / groupSize;
  if (collected_fi_ == nullptr || collected_fi_->slot_describe == nullptr ||
      collected_fi_->frame_len < m_frame_len || slot_num_ < 0 ||
      slot_num_ >= groupCount * groupSize)
    {
      return -1; // 帧尾不足五槽的部分不作为源组。
    }

  const slot_tag* fi = collected_fi_->slot_describe;
  if (fi[slot_num_].sti != global_sti || fi[slot_num_].busy != SLOT_1HOP)
    {
      return -1;
    }
  const int currentGroup = slot_num_ / groupSize;
  int currentFreeCount = 0;
  for (int slot = currentGroup * groupSize;
       slot < (currentGroup + 1) * groupSize; ++slot)
    {
      if (fi[slot].busy == SLOT_FREE)
        ++currentFreeCount;
    }
  if (currentFreeCount < 4)
    return -1;

  // 目标组至多四槽空闲；排除源组和全空组，允许四槽空闲组。
  std::vector<std::pair<int, int>> candidates;
  for (int group = 0; group < groupCount; ++group)
    {
      if (group == currentGroup)
        continue;
      const int begin = group * groupSize;
      const int end = begin + groupSize;
      int freeCount = 0;
      for (int slot = begin; slot < end; ++slot)
        {
          if (fi[slot].busy == SLOT_FREE)
            ++freeCount;
        }
      if (freeCount > 4)
        continue;
      for (int slot = begin; slot < end; ++slot)
        {
          // 组内计数只看FREE；实际BS候选仍排除锁定槽和已有调整候选。
          if (fi[slot].busy == SLOT_FREE && !fi[slot].locker &&
              slot != slot_adj_candidate_)
            candidates.emplace_back(slot, fi[slot].count_3hop);
        }
    }
  if (candidates.empty())
    return -1;

  std::sort(candidates.begin(), candidates.end(),
            [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
              return a.second < b.second;
            });
  const int topCount = std::min(10, static_cast<int>(candidates.size()));
  NS_ASSERT(m_uniformRandomVariable != nullptr);
  // 从前最多十个候选中随机选一个。
  const int selected = m_uniformRandomVariable->GetInteger(0, topCount - 1);
  return candidates[selected].first;
}

// 原非周期性 CSMA 时隙组的 BS 整理函数：当前不调用
int TdmaSatmac::adj_BCH_Sg() 
{
    slot_tag *fi_local_ = this->collected_fi_->slot_describe;  
    int i, j;
    int chosen_slot = -1;

    //std::cout << "开始时隙调整逻辑..." << std::endl;

    // 1. 检查当前时隙组是否可用
    int current_slot_group = slot_num_ / slot_group_length;
    int consecutive_free = 0;
    // std::cout << "当前节点时隙编号：" << slot_num_ 
    //           << "，所在时隙组：" << current_slot_group << std::endl;

    for (j = current_slot_group * slot_group_length; 
         j < (current_slot_group + 1) * slot_group_length; 
         j++) 
    {
        if (IsSlotFreeForSlotGroup (j)) 
        {
            consecutive_free++;
        }
        else 
        {
            consecutive_free = 0;
        }

        if (consecutive_free >= 2) 
        {
            // std::cout << "当前时隙组可用，满足至少2个连续空闲时隙，时隙组编号：" 
            //           << current_slot_group << std::endl;
            break;
        }
    }

    if (consecutive_free < 2) 
    {
        //std::cout << "当前时隙组不可用，不需要调整，直接返回-1" << std::endl;
		// for(int i = 0;i < m_frame_len; i++)
		// {
		// 	std::cout<<"slot "<<i<<" node "<<fi_local_[i].sti-1<<std::endl;
		// }
        return -1;
    }

    // 2. 收集不可用时隙组中的候选时隙
    std::vector<std::pair<int, int>> candidate_slots;

	for (i = 0; i < m_frame_len / slot_group_length; i++) 
	{
		int consecutive_free = 0;
		bool is_group_available = false; // 标记当前时隙组是否可用

		// 遍历时隙组内所有时隙
		for (j = i * slot_group_length; j < (i + 1) * slot_group_length; j++) 
		{
			if (IsSlotFreeForSlotGroup (j)) 
			{
				consecutive_free++;
			} 
			else 
			{
				consecutive_free = 0; // 遇到非空闲时隙，重置连续空闲计数
			}

			// 如果找到两个连续空闲时隙，标记该组为可用
			if (consecutive_free >= 2) 
			{
				is_group_available = true;
				break; // 当前组已经可用，无需继续检查
			}
		}

		// 如果当前时隙组不可用，收集空闲时隙
		if (!is_group_available) 
		{
			//std::cout << "发现不可用时隙组，编号：" << i << std::endl;

			for (j = i * slot_group_length; j < (i + 1) * slot_group_length; j++) 
			{
				if (IsSlotFreeForSlotGroup (j)) 
				{
					// std::cout << "    不可用时隙组中的空闲时隙：" << j 
					// 		<< "，C3H值：" << fi_local_[j].count_3hop << std::endl;
					candidate_slots.push_back({j, fi_local_[j].count_3hop});
				}
			}
		}
	}


    // 3. 从候选时隙中随机选择一个
    if (!candidate_slots.empty()) 
    {
        // 根据 count_3hop 排序
        std::sort(candidate_slots.begin(), candidate_slots.end(),
                  [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
                      return a.second < b.second; 
                  });

        // std::cout << "候选时隙排序后：" << std::endl;
        // for (const auto& slot : candidate_slots)
        // {
        //     std::cout << "    候选时隙：" << slot.first 
        //               << "，C3H值：" << slot.second << std::endl;
        // }

        // 对前 10 个候选时隙进行随机尝试
        int top_n = std::min(10, static_cast<int>(candidate_slots.size()));
        std::vector<std::pair<int, int>> top_candidates(candidate_slots.begin(), candidate_slots.begin() + top_n);

        //std::cout << "从前" << top_n << "个候选时隙中随机选择..." << std::endl;
        NS_ASSERT (m_uniformRandomVariable != 0);
        int random_index = m_uniformRandomVariable->GetInteger (0, top_n - 1);

        chosen_slot = top_candidates[random_index].first; // 随机选择一个时隙
        //std::cout << "随机选择的时隙：" << chosen_slot << std::endl;
    }
    else
    {
        //std::cout << "没有找到任何候选时隙，返回-1" << std::endl;
        return -1;
    }

    // 4. 返回选择的时隙编号
    //std::cout << "时隙调整成功，新时隙编号：" << chosen_slot << std::endl;
    return chosen_slot;
}




void TdmaSatmac::sg_opration(Ptr<Packet> p)
{
	CheckIsNeedSG();
	if(isNeedSg)
	{
		//TODO:initialize slot group
		if(node_state_ == NODE_WORK_FI)
		{
			const int slotGroupCount = std::min(
			    m_frame_len / slot_group_length,
			    static_cast<int>(m_sg_info.size()));
			if (m_slot_group < -1 || m_slot_group >= slotGroupCount)
			{
				NS_LOG_DEBUG("Discard invalid slot-group index " << m_slot_group
				             << " after frame-length change");
				m_slot_group = -1;
			}
			Ptr<UniformRandomVariable> rand = CreateObject<UniformRandomVariable>();
			std::array<int, 4> possible_values = {8, 10, 12, 14};
			int random_index = rand->GetInteger(0, possible_values.size() - 1);

			//std::cout<<"Time: "<<Simulator::Now().GetMicroSeconds()<<std::endl;
			if(m_slot_group == -1)
			{
				bool found = false;
				for (int i = 0; i < slotGroupCount; i++)
				{
				    if (m_sg_info[i].geohash == this->GetGeohash()) {
				        m_slot_group = i;
				        m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_MINE;
				        found = true;
				        break;
				    }
				}
				if (!found)
				{
				    int selectedSlotGroup = determine_SG();
				    if (selectedSlotGroup >= 0 &&
				        selectedSlotGroup < slotGroupCount &&
				        static_cast<std::size_t>(selectedSlotGroup) < m_sg_info.size())
				    {
				        m_slot_group = selectedSlotGroup;
				        m_sg_info[m_slot_group].geohash = this->GetGeohash();
				        m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_MINE;
				        m_sg_info[m_slot_group].t_valid = possible_values[random_index];
				    }
				    else
				    {
				        m_slot_group = -1;
				        NS_LOG_DEBUG("Node " << this->getNodePtr()->GetId()
				                     << " found no available slot group");
				    }
				}

				// std::cout<<"node "<<this->getNodePtr()->GetId()<<
				// 		" geohash : "<<this->GetGeohash()<<
				// 		" first choose slot_group : "<<m_slot_group
				// 		<<std::endl;
			}
			//节点离开原先的geohash区域
			else if(m_slot_group != -1 && m_sg_info[m_slot_group].geohash != this->GetGeohash() && m_sg_info[m_slot_group].geohash != -1)
			{
				// std::cout<<"Node: "<<this->getNodePtr()->GetId()<<
				// 			" leave the geohash: "<<m_sg_info[m_slot_group].geohash<<
				// 			" to: "<<this->GetGeohash()<<std::endl;

				// for(int i = 0; i < m_frame_len / slot_group_length; i++)
				// {
				// 	std::cout<<"Node: "<<this->getNodePtr()->GetId()<<
				// 				" slot_group "<<i<<" geohash: "<<m_sg_info[i].geohash<<
				// 				" t_valid: "<<m_sg_info[i].t_valid<<std::endl;
				// }

				if(m_sg_info[m_slot_group].t_valid > 0)
				{
					m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_1HOP;
				}

				// for(int i = 0; i < m_frame_len / slot_group_length; i++)
				// {
				// 	std::cout<<"Node: "<<this->getNodePtr()->GetId()<<
				// 				" slot_group "<<i<<" geohash: "<<m_sg_info[i].geohash<<
				// 				" t_valid: "<<m_sg_info[i].t_valid<<std::endl;
				// }

				//重新选择一个时隙组
				int selectedSlotGroup = determine_SG();
				if (selectedSlotGroup < 0 ||
				    selectedSlotGroup >= slotGroupCount ||
				    static_cast<std::size_t>(selectedSlotGroup) >= m_sg_info.size())
				{
					m_slot_group = -1;
					NS_LOG_DEBUG("Node " << this->getNodePtr()->GetId()
					             << " found no replacement slot group");
				}
				else if(m_sg_info[selectedSlotGroup].geohash == -1)
				{
					m_slot_group = selectedSlotGroup;
					m_sg_info[m_slot_group].geohash = this->GetGeohash();
					m_sg_info[m_slot_group].t_valid = possible_values[random_index];
					m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_MINE;
				}
				else if(m_sg_info[selectedSlotGroup].geohash ==this->GetGeohash())
				{
					m_slot_group = selectedSlotGroup;
					m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_MINE;
				}
				else
				{
					m_slot_group = -1;
				}
				// std::cout<<"node "<<this->getNodePtr()->GetId()<<
				// 		" geohash : "<<this->GetGeohash()<<
				// 		" change slot_group to: "<<m_slot_group<<std::endl;
			}
		}
	}
	else  // 本节点当前没有非周期包
	{
		// A slot group is leased to the geohash area, not to one queued
		// packet.  Keep the local membership and continue advertising it even
		// when this node's queue is temporarily empty.  slotgroupHandler() is
		// the normal release point and clears the lease only after t_valid has
		// counted down to zero.
		const int slotGroupCount = std::min(
		    m_frame_len / slot_group_length,
		    static_cast<int>(m_sg_info.size()));
		if (m_slot_group >= slotGroupCount)
		{
			NS_LOG_WARN("Discard invalid slot-group index " << m_slot_group
			            << " after frame-length change");
			m_slot_group = -1;
		}
		else if (m_slot_group >= 0 && m_sg_info[m_slot_group].t_valid <= 0)
		{
			m_sg_info[m_slot_group].geohash = -1;
			m_sg_info[m_slot_group].sg_busy = SLOT_GROUP_FREE;
			m_slot_group = -1;
		}
	}

	// Keep disseminating an active geohash lease until its t_valid reaches
	// zero.  This lets other nodes in the same geohash continue to discover
	// and use the shared slot group even if this node has no packet right now.
	if (node_state_ == NODE_WORK_FI &&
	    m_slot_group >= 0 &&
	    m_sg_info[m_slot_group].t_valid > 0)
	{
		SlotGroupTag tag;
		tag.SetFrameLen(m_frame_len);
		tag.SetGlobalSti(global_sti);
		tag.SetSlotGroupInfo(m_sg_info);
		tag.Set_MSlotGroup(m_slot_group);
		p->AddPacketTag(tag);
	}
}
}
