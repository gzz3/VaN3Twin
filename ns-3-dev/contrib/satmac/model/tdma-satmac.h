#ifndef TDMA_SATMAC_H
#define TDMA_SATMAC_H

#include "ns3/data-rate.h"
#include "ns3/nstime.h"
#include "tdma-mac.h"
#include "tdma-mac-low.h"
#include "tdma-mac-queue.h"
#include "satmac-common.h"
#include "ns3/random-variable-stream.h"
#include "ns3/mobility-model.h"
#include <deque>
#include <map>
#include <vector>
#include <string>
#include "ns3/vector.h"

#include "ns3/output-stream-wrapper.h"
#include "ns3/trace-helper.h"
#include <unordered_set>
#include <unordered_map>




namespace ns3 {

class WifiMacHeader;
class TdmaMacLow;
class TdmaMac;
class RegularWifiMac;
class SlotGroupTag;
class SlotGroupHeader;

class TransmissionListenerUseless
{
public:
  /**
   * Create a TransmissionListener for the given DcaTxop.
   *
   * \param txop
   */
	TransmissionListenerUseless ():txok(false)
  {
  }

  virtual ~TransmissionListenerUseless ()
  {
  }

  virtual void GotCts (double snr)
  {

  }
  virtual void MissedCts (void)
  {

  }
  virtual void GotAck (double snr)
  {

  }
  virtual void MissedAck (void)
  {

  }
  virtual void StartNextFragment (void)
  {
  }
  virtual void StartNext (void)
  {
  }
  virtual void Cancel (void)
  {
  }
  virtual void EndTxNoAck (void);

	bool isTxok() const {
		return txok;
	}

	void setTxok(bool txok) {
		this->txok = txok;
	}

private:
  bool txok;

};

class TdmaSatmac : public TdmaMac
{
public:
  static TypeId GetTypeId (void);
  static void ResetDebugCounters (void);
  static uint64_t GetSlotGroupStartCount (void);
  static uint64_t GetSlotGroupHandlerEnterCount (void);
  static uint64_t GetCheckIsNeedSgCallCount (void);
  static uint64_t GetCheckIsNeedSgTrueCount (void);
  static uint64_t GetRefreshRunConfigCallCount (void);
  static uint64_t GetRefreshRunConfigExplicitBypassCount (void);
  static uint64_t GetSlotGroupEnabledAtFiCount (void);
  static uint64_t GetSlotGroupDisabledAtFiCount (void);
  static uint64_t GetGenerateSendFiPacketCount (void);
  static uint64_t GetNodeListenStateCount (void);
  static uint64_t GetNodeWaitRequestStateCount (void);
  static uint64_t GetNodeRequestStateCount (void);
  static uint64_t GetNodeWorkFiStateCount (void);
  static uint64_t GetInitializeCallCount (void);
  static uint64_t GetStartCallCount (void);
  static uint64_t GetSlotHandlerEnterCount (void);
  static uint64_t GetStartPtrMismatchCount (void);
  static uint64_t GetSlotHandlerPtrMismatchCount (void);

  TdmaSatmac ();
  ~TdmaSatmac ();


  // inherited from TdmaMac.
  virtual void Enqueue (Ptr<const Packet> packet, Mac48Address to, Mac48Address from);
  virtual void Enqueue (Ptr<const Packet> packet, Mac48Address to);
  virtual void Enqueue (Ptr<const Packet> packet, WifiMacHeader hdr);
  virtual bool SupportsSendFrom (void) const;
  virtual void SetForwardUpCallback (Callback<void, Ptr<Packet>, const WifiMacHeader*> upCallback);
  virtual void SetLinkUpCallback (Callback<void> linkUp);
  virtual void SetLinkDownCallback (Callback<void> linkDown);
  virtual Mac48Address GetAddress (void) const;
  virtual Ssid GetSsid (void) const;
  virtual void SetAddress (Mac48Address address);
  virtual void SetSsid (Ssid ssid);
  virtual Mac48Address GetBssid (void) const;
  virtual void SetDevice (Ptr<TdmaNetDevice> device);
  virtual Ptr<TdmaNetDevice> GetDevice (void) const;
  virtual void NotifyTx (Ptr<const Packet> packet);
  virtual void NotifyTxDrop (Ptr<const Packet> packet);
  virtual void NotifyRx (Ptr<const Packet> packet);
  virtual void NotifyPromiscRx (Ptr<const Packet> packet);
  virtual void NotifyRxDrop (Ptr<const Packet> packet);
  virtual void SetTxQueueStartCallback (Callback<bool,uint32_t> queueStart);
  virtual void SetTxQueueStopCallback (Callback<bool,uint32_t> queueStop);
  virtual uint32_t GetQueueState (uint32_t index);
  virtual uint32_t GetNQueues (void);
  virtual void Initialize (void);
  void SetSlotGroupConfig (bool enabled,
                           bool adjustEnabled,
                           double adjustRatioLow,
                           double adjustRatioHigh);
  // 本节点最近已结算窗口的反馈；无样本时valid=false，不能将零值解释为性能良好。
  struct LocalFeedbackMetrics
  {
    Time communicationAccessDelay = Seconds (0);//通信平均接入时延
    uint64_t communicationSamples = 0;
    Time communicationWindowStart = Seconds (0);
    bool communicationValid = false;
    double perceptionSuccessRate = 0.0;//感知完成率
    uint64_t perceptionGenerated = 0;
    uint64_t perceptionCompleted = 0;
    Time perceptionWindowStart = Seconds (0);
    bool perceptionValid = false;
  };
  void RecordPeriodicAccessDelay (Time delay);
  LocalFeedbackMetrics GetLocalFeedbackMetrics () const;
  bool RequestPerception (uint32_t requiredSlots = 1);
  bool IsPerceptionExecuting (void) const;
  uint32_t GetPerceptionRequestCount (void) const;
  uint32_t GetPerceptionAcceptCount (void) const;
  uint32_t GetPerceptionExecuteCount (void) const;
  uint32_t GetPerceptionInterruptedCount () const { return perception_interrupted_count_; }
  const char* GetPerceptionResourceStateName () const;
  uint32_t GetPerceptionResourceLength () const { return perception_slot_count_; }
  uint32_t GetPerceptionDropQueueFullCount (void) const;
  uint32_t GetPerceptionDropTimeoutCount (void) const;
  uint32_t GetPerceptionQueueDepth (void) const;
  Time GetPerceptionTotalWaitTime (void) const;
  uint32_t GetPerceptionResourceHoldFrames (void) const;
  uint32_t GetPerceptionIdleFrameCount (void) const;
  uint32_t GetPerceptionResourceReleaseCount (void) const;
  int GetCommunicationSlotNum (void) const;
  int GetPerceptionSlotNum (void) const;
  bool IsPerceptionSlotValid (void) const;
  int GetSlotResourceDemandType (int slot) const;
  uint32_t GetReceivedPerceptionFiSlotCount (void) const;
  uint32_t GetKnownPerceptionSlotCount (void) const;
  std::string GetKnownPerceptionSlotSummary (void) const;
  void SetPerceptionReadCallback (Callback<void, int, Time> cb);
  void SetPerceptionTwoHopReuseEnabled (bool enabled);
  bool GetPerceptionTwoHopReuseEnabled (void) const;
  uint32_t GetPerceptionTwoHopReuseSelectionCount (void) const;
  uint32_t GetPerceptionInvalidOneHopSelectionCount (void) const;

  void Receive (Ptr<Packet> packet, const WifiMacHeader *hdr);
  /**
   * \param packet packet to send
   * \param hdr header of packet to send.
   *
   * Store the packet in the internal queue until it
   * can be sent safely.
   */
  void Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr);
  void SetMaxQueueSize (uint32_t size);
  void SetMaxQueueDelay (Time delay);
  Ptr<SimpleWirelessChannel> GetChannel (void) const;
  Ptr<TdmaMacLow> GetTdmaMacLow (void) const;
  void RequestForChannelAccess (void);

  void StartTransmission (uint64_t transmissionTime);
  /**
   * \param slotTime the duration of a slot.
   *
   * It is a bad idea to call this method after RequestAccess or
   * one of the Notify methods has been invoked.
   */
  void SetSlotTime (Time slotTime);
  /**
   */
  void SetGuardTime (Time guardTime);
  /**
   */
  void SetDataRate (DataRate bps);
  void SetWifiDownCallback (Callback<bool, Ptr<Packet>, WifiMacHeader> downCallback);
  void SetWifiTxTimeCallback (Callback<Time, Ptr<const Packet>, const WifiMacHeader&> txTimeCallback);

  /**
   */
  void SetInterFrameTimeInterval (Time interFrameTime);
  /**
   */
  Time GetSlotTime (void) const;
  /**
   */
  Time GetGuardTime (void) const;
  /**
   */
  DataRate GetDataRate (void) const;
  /**
   */
  Time GetInterFrameTimeInterval (void) const;

  void SetGlobalSti(int sti);
  int GetGlobalSti(void) const;

  void SetFrameLen(int framelen);
  int GetFrameLen(void) const;

  void SetSlotLife(int slotlife_perframe);
  int GetSlotLife(void) const;

  void SetC3HThreshold(int c3h_threshold);
  int GetC3HThreshold(void) const;

  void SetAdjThreshold(int adj_threshold);
  int GetAdjThreshold(void) const;

  void SetRandomBchIfSingle(int flag);
  int GetRandomBchIfSingle(void) const;

  int getChooseBchRandomSwitch() const;
  void setChooseBchRandomSwitch(int chooseBchRandomSwitch);

  void SetAdjEnable(int flag);
  int GetAdjEnable(void) const;

  void SetAdjFrameEnable(int flag);
  int GetAdjFrameEnable(void) const;

  void SetAdjFrameLowerBound(int lowerbound);
  int GetAdjFrameLowerBound(void) const;
  
  void SetAdjFrameUpperBound(int upperbound);
  int GetAdjFrameUpperBound(void) const;

  void SetSlotMemory(int flag);
  int GetSlotMemory(void) const;
  
  void StartTdmaSessions (void);
  void SetChannel (Ptr<SimpleWirelessChannel> c);
  virtual void Start (void);

  Time CalculateTxTime (Ptr<const Packet> packet);
  Time CalculateTxTime (Ptr<const Packet> packet, const WifiMacHeader& hdr);

	int getWifimaclowFlag() const {
		return m_wifimaclow_flag;
	}

	void setWifimaclowFlag(int wifimaclowFlag) {
		m_wifimaclow_flag = wifimaclowFlag;
	}

	double getFrameadjCutRatioEhs() const {
		return frameadj_cut_ratio_ehs_;
	}

	void setFrameadjCutRatioEhs(double frameadjCutRatioEhs) {
		frameadj_cut_ratio_ehs_ = frameadjCutRatioEhs;
	}

	double getFrameadjCutRatioThs() const {
		return frameadj_cut_ratio_ths_;
	}

	void setFrameadjCutRatioThs(double frameadjCutRatioThs) {
		frameadj_cut_ratio_ths_ = frameadjCutRatioThs;
	}

	double getFrameadjExpRatio() const {
		return frameadj_exp_ratio_;
	}

	void setFrameadjExpRatio(double frameadjExpRatio) {
		frameadj_exp_ratio_ = frameadjExpRatio;
	}

	std::string getTraceOutFile() {
		return m_traceOutFile;
	}

	void setTraceOutFile(std::string traceOutFile) {
		m_traceOutFile = traceOutFile;

//	    AsciiTraceHelper ascii;
//	    m_log_lpf_stream = ascii.CreateFileStream(m_traceOutFile);
	}

	Ptr<Node> getNodePtr() {
		return m_nodePtr;
	}

	void setNodePtr(Ptr<Node> nodePtr) {
		m_nodePtr = nodePtr;
	}

	int getVemacMode() const {
		return vemac_mode_;
	}

	void setVemacMode(int vemacMode) {
		vemac_mode_ = vemacMode;
	}

	std::map<int, int> m_neighborCountMap;
private:
  static Time GetDefaultSlotTime (void);
  static Time GetDefaultGuardTime (void);
  static DataRate GetDefaultDataRate (void);
  static int GetDefaultFrameLen(void) ;
  static int GetDefaultSlotLife(void) ;
  static int GetDefaultC3HThreshold(void) ;
  static int GetDefaultAdjThreshold(void) ;
  static int GetDefaultRandomBchIfSingle(void) ;
  static int GetDefaultChooseBchRandomSwitch(void);
  static int GetDefaultAdjEnable(void) ;
  static int GetDefaultAdjFrameEnable(void) ;
  static int GetDefaultAdjFrameLowerBound(void) ;
  static int GetDefaultAdjFrameUpperBound(void) ;
  static int GetDefaultSlotMemory(void) ;
  static double GetDefaultFrameadjCutRatioEhs();
  static double GetDefaultFrameadjCutRatioThs();
  static double GetDefaultFrameadjExpRatio();

  void ForwardUp  (Ptr<Packet> packet, const WifiMacHeader *hdr);
  void TxOk (const WifiMacHeader &hdr);
  void TxFailed (const WifiMacHeader &hdr);
  virtual void DoDispose (void);
//  virtual void DoInitialize (void);
  TdmaSatmac (const TdmaSatmac & ctor_arg);
  TdmaSatmac &operator = (const TdmaSatmac &o);
  void TxQueueStart (uint32_t index);
  void TxQueueStop (uint32_t index);
  void SendPacketDown (Time remainingTime);
  void SendFiDown (Ptr<Packet> packet, WifiMacHeader hdr, uint64_t perceptionGeneration, int perceptionFrame, bool perceptionClaim);

  void WaitWifiState(void);

  double get_channel_utilization();
  /*
   * slot_tag and fi handle functions
   */
  void slotHandler ();
  /* Determining which slot will be selected as BCH. */
  int determine_BCH(bool strict);
  void show_slot_occupation(void);
  void recvFI(Ptr<Packet> p);

  //void clear_Local_FI(int begin_slot, int end_slot, int slot_num);
  /* Translating the fi_local_ to a FI_packet transmitted */
  unsigned char* generate_Slot_Tag_Code(slot_tag *st);
  //void update_slot_tag(unsigned char* buffer,unsigned int &byte_pos,unsigned int &bit_pos, int slot_pos, unsigned long long recv_sti);
  //void set_cetain_slot_tag(int index, unsigned char busy,unsigned long long sti, unsigned char psf, unsigned char ptp);
  void generate_send_FI_packet();

  //void update_slot_tag(unsigned char* buffer,unsigned int &byte_pos,unsigned int &bit_pos, int slot_pos, unsigned int recv_sti);
  Frame_info * get_new_FI(int slot_count);
  void fade_received_fi_list(int time);
  bool isNewNeighbor(int sid);
  bool isSingle(void);
  void synthesize_fi_list();
  void merge_fi(Frame_info* base, Frame_info* append, Frame_info* decision);
  void clear_FI(Frame_info *fi);
  void clear_others_slot_status();
  void clear_2hop_slot_status();
  void clear_Decision_FI();
  int find_slot(int type, Frame_info* fi);
  int slot_available(int slot_num);

  bool adjust_is_needed(int slot_num);
  void adjFrameLen();
  void merge_local_frame();
  void print_slot_status(void);
  /**
   * The trace source fired when packets come into the "top" of the device
   * at the L3/L2 transition, before being queued for transmission.
   *
   * \see class CallBackTraceSource
   */
  TracedCallback<Ptr<const Packet> > m_macTxTrace;

  /**
   * The trace source fired when packets coming into the "top" of the device
   * are dropped at the MAC layer during transmission.
   *
   * \see class CallBackTraceSource
   */
  TracedCallback<Ptr<const Packet> > m_macTxDropTrace;

  /**
   * The trace source fired for packets successfully received by the device
   * immediately before being forwarded up to higher layers (at the L2/L3
   * transition).  This is a promiscuous trace.
   *
   * \see class CallBackTraceSource
   */
  TracedCallback<Ptr<const Packet> > m_macPromiscRxTrace;

  /**
   * The trace source fired for packets successfully received by the device
   * immediately before being forwarded up to higher layers (at the L2/L3
   * transition).  This is a non- promiscuous trace.
   *
   * \see class CallBackTraceSource
   */
  TracedCallback<Ptr<const Packet> > m_macRxTrace;

  /**
   * The trace source fired when packets coming into the "top" of the device
   * are dropped at the MAC layer during reception.
   *
   * \see class CallBackTraceSource
   */
  TracedCallback<Ptr<const Packet> > m_macRxDropTrace;

  /**
   * The `m_BCHTrace` trace source. Track the transmission of v2x message (announce)
   */
  TracedCallback<> m_BCHTrace;


  Callback<void, Ptr<Packet>, const WifiMacHeader*> m_upCallback;
  Callback<bool, Ptr<Packet>, WifiMacHeader> m_wifiDownCallback;
  Callback<Time, Ptr<const Packet>, const WifiMacHeader&> m_wifiTxTimeCallback;
  Callback<bool,uint32_t> m_queueStart;
  Callback<bool,uint32_t> m_queueStop;

  Callback<void,slot_tag*,std::map<int, int>,int,std::map<int,std::vector<int>>> m_AppCallback;

  Ptr<TdmaNetDevice> m_device;
  Ptr<TdmaMacQueue> m_queue;
  int m_wifimaclow_flag;
  Ptr<TdmaMacLow> m_low;
  TransmissionListenerUseless *m_transmissionListener;
  Ptr<SimpleWirelessChannel> m_channel;
  Ssid m_ssid;
  Ptr<Node> m_nodePtr;

//  Time m_lastRxStart;
//  Time m_lastRxDuration;
//  bool m_lastRxReceivedOk;
//  Time m_lastRxEnd;
//  Time m_lastTxStart;
//  Time m_lastTxDuration;
//  EventId m_accessTimeout;
  DataRate m_bps;
  uint32_t m_slotTime;
  uint32_t m_guardTime;
  uint32_t m_tdmaInterFrameTime;
  uint32_t m_slotRemainTime;
  uint64_t m_lastpktUsedTime;
  Time m_fiToDataDelay;

///////////////////////////////////////////////
// SATMAC
///////////////////////////////////////////////
// life time (frames) of a slot
int slot_lifetime_frame_;
// slot candidate count_3hop threshold
int c3hop_threshold_;

int delay_init_frame_num_;
int random_bch_if_single_switch_;
int choose_bch_random_switch_;

// The time duration for each slot.
//double slot_time_;
/* The start time for whole TDMA scheduling. */
//double start_time_;
/* Data structure for tdma scheduling. */
//static int active_node_;			// How many nodes needs to be scheduled
//static int *tdma_schedule_;

int slot_num_;						// The slot number it's allocated.
int slot_adj_candidate_;
int bch_slot_lock_;
//static int *tdma_preamble_; 	   // The preamble data structure.
// When slot_count_ = active_nodes_, a new preamble is needed.
int slot_count_;
long long total_slot_count_;

// How many packets has been sent out?
static int tdma_ps_;
static int tdma_pr_;

//added variables
int m_frame_len;
//int max_frame_len_;
int global_sti;
int global_psf;

//slot_tag **fi_list_;
Frame_info *decision_fi_;
Frame_info *collected_fi_;
Frame_info *received_fi_list_;

NodeState node_state_;
SlotState slot_state_;
int backoff_frame_num_;
int enable;
int vemac_mode_;
int adj_ena_;
int adj_free_threshold_;
int adj_single_slot_ena_;
int adj_frame_ena_;
int adj_frame_lower_bound_;
int adj_frame_upper_bound_;
int slot_memory_;
bool testmode_init_flag_;

Time last_log_time_;
int collision_count_;
int localmerge_collision_count_;
int adj_count_total_;
int adj_count_success_;
int request_fail_times;
int no_avalible_count_;
int waiting_frame_count;
int packet_sended;
int packet_received;
int frame_count_;
int continuous_work_fi_;
int continuous_work_fi_max_;
//int safe_recv_count_;
//int safe_send_count_;
int recv_fi_count_;
int send_fi_count_;

struct PerceptionRequest
{
  uint32_t sequence; //感知任务编号
  Time requestTime; //产生时间
  uint32_t requiredSlots; // 所需连续槽数

  PerceptionRequest ()
    : sequence (0),
      requestTime (Seconds (0)),
      requiredSlots (1)
  {
  }

  PerceptionRequest (uint32_t seq, Time t, uint32_t slots = 1)
    : sequence (seq),
      requestTime (t),
      requiredSlots (slots)
  {
  }
};

int m_start_delay_frames;
// 一秒窗口，按时间编号；结算后删除旧桶，不保存逐包/逐任务历史。
struct LocalFeedbackWindow
{
  uint64_t communicationSamples = 0;
  Time communicationDelaySum = Seconds (0);
  uint64_t perceptionGenerated = 0;
  uint64_t perceptionCompleted = 0;
  Time latestDeadline = Seconds (0);
};
std::map<int64_t, LocalFeedbackWindow> m_localFeedbackWindows;
LocalFeedbackMetrics m_localFeedbackMetrics;
EventId m_localFeedbackEvent;
int64_t m_nextCommunicationWindow = 0;
int64_t m_nextPerceptionWindow = 0;
// 两个连续成熟窗口满足条件才形成一次扩帧请求
uint32_t m_feedbackExpandStreak = 0;
bool m_feedbackExpandPending = false;
// 通信接入时延连续两个有效窗口超过70ms时，请求缩帧。
uint32_t m_feedbackShrinkStreak = 0;
bool m_feedbackShrinkPending = false;
void ResetShrinkFeedback ();
void EvaluateShrinkFeedback (const LocalFeedbackWindow& window);
void ResetExpansionFeedback ();
void EvaluateExpansionFeedback (const LocalFeedbackWindow& window);
void ResetLocalFeedback ();
void UpdateLocalFeedback ();
void RecordPerceptionGenerated (Time generatedAt);
void RecordPerceptionCompleted (Time generatedAt);
std::deque<PerceptionRequest> m_perceptionQueue;
uint32_t m_perceptionQueueLimit;
Time m_perceptionMaxDelay; //从任务产生到完成的期限
PerceptionRequest m_activePerceptionRequest;
EventId m_perceptionCompletionEvent;
bool m_perceptionExecuting = false;
Time m_activePerceptionWait;
uint32_t m_nextPerceptionSequence;
uint32_t perception_request_count_;
uint32_t perception_accept_count_;
uint32_t perception_execute_count_;
uint32_t perception_interrupted_count_ = 0;
int m_activePerceptionStartSlot = -1;
int m_activePerceptionFrameLength = 0;
uint32_t perception_drop_queue_full_count_;
uint32_t perception_drop_timeout_count_;
Time perception_total_wait_time_;
Callback<void, int, Time> m_perceptionReadCallback;
int perception_slot_num_; //当前节点本地选出来的感知 slot 编号
uint32_t perception_slot_count_; //本节点实际保留的资源长度；未分配为0，当前运行只分配1槽
bool perception_slot_valid_;  //候选范围有效不等于已经允许执行
  enum class PerceptionResourceState { NONE, REQUESTING, RESERVED };
  PerceptionResourceState m_perceptionResourceState = PerceptionResourceState::NONE;
  uint64_t m_perceptionGeneration = 0; //本地申请身份，防止延迟发送的旧FI确认新申请
  bool m_perceptionAdvertised = false;
  bool m_perceptionClaimPrepared = false; //仅FI构造前复查成功后，才允许写入自身占用
  Time m_perceptionAdvertisedAt; //首次成功通告时间，帧长变化不清零
  int m_perceptionRequestFrame = 0; //当前申请报文的帧长，用于拦截旧FI，不是确认等待时长
  Time m_perceptionRetryAt;
  Ptr<UniformRandomVariable> m_perceptionBackoffRandom; //独立随机流，不消耗通信选槽随机数
  // 迁移
  int m_perceptionMoveStartSlot = -1;
  uint32_t m_perceptionMoveSlotCount = 0;
  int m_perceptionMoveFrame = 0;
  bool m_perceptionMovePrepared = false;
  bool m_perceptionMoveAdvertised = false;
  Time m_perceptionMoveAdvertisedAt;
  bool BeginPerceptionMove ();
  bool IsPerceptionMoveValid () const;
  void PreparePerceptionMove ();
  void CheckPerceptionMoveAdmission ();
  void ClearPerceptionMove ();
  bool IsPerceptionAllocationValid () const; //候选检查与已声明资源检查分离
  void RefreshPerceptionRequestFrame (); // 有效申请随帧长变化重新通告，不释放资源
  void PreparePerceptionClaim ();
  void AbandonPerceptionClaim ();
  void CheckPerceptionAdmission ();
  void BackoffPerceptionRequest ();
bool perception_two_hop_reuse_enabled_; //是否允许复用两跳邻居的感知 slot
uint32_t perception_two_hop_reuse_selection_count_; //临时验证：选择两跳感知资源的次数
uint32_t perception_invalid_one_hop_selection_count_; //临时验证：错误选择一跳感知资源的次数
uint32_t received_perception_fi_slot_count_;
uint32_t perception_resource_hold_frames_;
uint32_t perception_idle_frame_count_;
uint32_t perception_resource_release_count_;

double frameadj_cut_ratio_ths_;
double frameadj_cut_ratio_ehs_;
double frameadj_exp_ratio_;
//#define FRAMEADJ_CUT_RATIO_THS 0.4
//#define FRAMEADJ_CUT_RATIO_EHS 0.6
//#define frameadj_exp_ratio_ 0.9

Ptr<MobilityModel> Mobility_;
bool location_initialed_;
bool direction_initialed_;
Vector last_location_;
Vector curr_location_;
int direction_;

std::string m_traceOutFile;
Ptr<OutputStreamWrapper> m_log_lpf_stream;
/// Provides uniform random variables.
Ptr<UniformRandomVariable> m_uniformRandomVariable;


/*Slot Group*/
public:
	Ptr<TdmaMacQueue> GetTdmaQueue(){
		return m_queue;
	}

void NotifyConflictDetected(Time conflictTime, Ptr<Node> conflictNode);

protected:

private:
  bool slotgroup_ena;//是否启用时隙组
  bool m_hasExplicitSlotGroupConfig;
	int m_slot_group;//本节点时隙组
	int slot_group_length;//时隙组长度
	long long total_slot_group_count;
	int slot_group_count;//当前时隙组index
	bool adj_ena_sg;//时隙调整为了时隙组
	bool isNeedSg;//是否需要时隙组
	bool isNeed_adj_Sg;//是否需要调整时隙为了时隙组
  double adjRatio_low_sg;
  double adjRatio_high_sg;

	std::array<slot_group_info, SLOT_GROUP_LENGTH> m_sg_info;

	/*时隙组调度*/
	EventId slotgroupHandlerEvent;
	EventId slotGroupOperationEvent;
	EventId slotGroupEndEvent;
	uint64_t slotGroupWindowGeneration;
	void slotgroupHandler();
	void SlotGroupStart();
	void SlotGroupEnd(uint64_t windowGeneration);
	EventId midSlotListeningEvent;
	void StartMidSlotListening();
	void MidSlotListening();
	void ExecuteSlotGroupOperations();

	int GetGeohash();
	int determine_SG();
	void merge_sgi(SlotGroupTag recv_sgi_tag);
  void CheckIsNeedSG();
  void RefreshRunConfig ();
  double get_available_slot_group_ratio();
  int adj_BCH_Sg();
  int adj_BCH_PerceptionSg(); //仅返回五槽组布局调整的BS候选，不直接迁移
  void sg_opration(Ptr<Packet> p);
  void SendSgiDown(Ptr<Packet> packet, WifiMacHeader header);
  void CleanupExpiredPerceptionRequests (void);
  bool HasPendingPerceptionRequest (void);
  bool ExecutePendingPerceptionRequest (void);
  bool IsActivePerceptionResourceValid () const;
  void InterruptPerceptionRequest ();
  void CompletePerceptionRequest (void);
  void ReadPerceptionData (void);
  void ClearLocalPerceptionResourceMark (void);
  void MarkLocalCommunicationResourceSlot (void);
  void MarkLocalPerceptionResourceSlot (void);
  bool IsLocalPerceptionResourceSlot (int slot) const;
  bool IsLocalPerceptionResourceValid (void) const;
  void ApplyReceivedResourceDemandType (slot_tag& localTag,
                                        const slot_tag& recvTag) const;
  bool IsReusableTwoHopPerceptionSlot (int slot) const;
  bool IsSlotAvailableForLocalPerception (int slot) const;
  // 感知专用五槽组，与CSMA时隙组配置独立；只查询，不缓存组状态。
  static constexpr int PERCEPTION_GROUP_SIZE = 5;
  enum class PerceptionGroupState
  {
    UNAVAILABLE, //无合法槽；组号越界或缺少时隙表时也保守返回此状态
    PARTIAL,     //1～4个槽对本节点感知可用
    FULL         //5个槽全部可用，允许包含本节点可继续保留的感知槽
  };
  int GetPerceptionGroupCount (void) const;
  int GetPerceptionGroupStartSlot (int group) const; //非法组号返回-1
  int GetPerceptionTailStartSlot (void) const;
  PerceptionGroupState GetPerceptionGroupState (int group) const;
  bool AreAdjacentPerceptionGroupsAvailable (int firstGroup) const;
  // 只查询候选，不修改FI或分配状态；由UpdateLocalPerceptionSlot提交分配。
  bool IsPerceptionBlockAvailable (int start, uint32_t requiredSlots) const;
  int SelectFixedGroupPerceptionBlock (uint32_t requiredSlots) const;
  // 仅查询缩帧后前半帧的候选，尚未接入迁移流程。
  int SelectFrontHalfPerceptionBlock (uint32_t requiredSlots) const;
  int SelectFixedGroupPerceptionBlockInRange (uint32_t requiredSlots,
                                             int endSlotExclusive) const;
  bool IsSlotFreeForSlotGroup (int slot) const;
  int GetSlotGroupMaxConsecutiveFreeSlots (int slotGroup,
                                           int unavailableSlot = -1) const;
  int DeterminePerceptionResourceSlot (void);
  void UpdateLocalPerceptionSlot (void);
  bool TryExecuteLocalPerceptionSlot (void);

	std::string m_channel_utilization_OutFile;

};

} // namespace ns3


#endif /* TDMA_SATMAC_H */
