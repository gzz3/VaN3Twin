// Temporary integration scenario. Delete this file to remove the test.
// Access is exposed only in this test translation unit; production files are unchanged.
#include <bits/stdc++.h>
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/wifi-module.h"
#include "ns3/tdma-mac.h"
#include "ns3/tdma-mac-low.h"
#include "ns3/tdma-mac-queue.h"
#define private public
#define protected public
#include "ns3/tdma-satmac.h"
#undef private
#undef protected
#define main NormalExampleMain
#include "v2x_communication_example.cc"
#undef main

static std::string testCase="success";
static bool noSpaceVerified=false;
static uint32_t completedAtEnable=0;
static uint64_t noSpaceChecks=0;
static bool seeded=false, enabled=false, announced=false, moved=false, shrunk=false;
static int oldStart=-1;
static std::string lastSnapshot;
static void Demand ()
{
  if (Simulator::Now () >= Seconds (9)) return;
  auto m=g_perceptionSatmacs.at(0);
  NS_ABORT_MSG_IF (!m->RequestPerception(5), "test demand rejected");
  if (!seeded)
    {
      // Only steer an UNANNOUNCED candidate; FI declaration and confirmation remain real.
      m->UpdateLocalPerceptionSlot();
      NS_ABORT_MSG_IF(m->m_perceptionClaimPrepared, "candidate already declared");
      for(int s=35;s+5<=64;s+=5)
        if(m->IsPerceptionBlockAvailable(s,5)) {oldStart=s;break;}
      NS_ABORT_MSG_IF(oldStart<0, "no back-half candidate");
      m->perception_slot_num_=oldStart;
      seeded=true;
      std::cout<<"TEST seed candidate="<<oldStart<<"-"<<oldStart+4<<std::endl;
    }
  Simulator::Schedule(MilliSeconds(100), &Demand);
}
// Six real peer nodes reserve one sensing slot in each front-half five-slot group.
// Only unannounced candidate positions are steered; all ownership is learned via FI.
// no-space uses sensing blockers rather than steering communication BS positions.
// Peers keep frame adjustment off; only the tested node enables it. BS logic is unchanged.
static void BlockerDemand (uint32_t index)
{
  if(Simulator::Now()>=Seconds(9)) return;
  auto m=g_perceptionSatmacs.at(index);
  NS_ABORT_MSG_IF(!m->RequestPerception(1),"blocker request rejected");
  if(Simulator::Now()==Seconds(3)) {
    m->UpdateLocalPerceptionSlot();
    NS_ABORT_MSG_IF(m->m_perceptionClaimPrepared,"blocker already declared");
    int chosen=-1;
    for(int slot=(index-1)*5;slot<int(index*5);++slot) {
      bool bs=false;
      for(auto n:g_perceptionSatmacs) if(n->slot_num_==slot) bs=true;
      if(!bs && m->IsPerceptionBlockAvailable(slot,1)) {chosen=slot;break;}
    }
    NS_ABORT_MSG_IF(chosen<0,"cannot seed blocker in group");
    m->perception_slot_num_=chosen;
    std::cout<<"TEST blocker node="<<index<<" candidate="<<chosen<<std::endl;
  }
  Simulator::Schedule(MilliSeconds(100),&BlockerDemand,index);
}
static void Observe ()
{
  auto m=g_perceptionSatmacs.at(0);
  std::ostringstream out;
  out<<"frame="<<m->m_frame_len<<" old/service="<<m->perception_slot_num_
     <<" state="<<m->GetPerceptionResourceStateName()<<" candidate="<<m->m_perceptionMoveStartSlot
     <<" prepared="<<m->m_perceptionMovePrepared<<" advertised="<<m->m_perceptionMoveAdvertised;
  if(out.str()!=lastSnapshot) {std::cout<<"TEST t="<<Simulator::Now().GetSeconds()<<" "<<out.str()<<std::endl;lastSnapshot=out.str();}
  if(seeded && !enabled && m->m_perceptionResourceState==TdmaSatmac::PerceptionResourceState::RESERVED)
    {
      NS_ABORT_MSG_IF(m->perception_slot_num_!=oldStart || (testCase=="success" && m->SelectFrontHalfPerceptionBlock(5)<0),"test precondition failed");
      enabled=true;
      if(testCase=="success") for(auto n:g_perceptionSatmacs) n->SetAdjFrameEnable(1);
      else {
        NS_ABORT_MSG_IF(m->SelectFrontHalfPerceptionBlock(5)!=-1,"no-space precondition not satisfied");
        m->SetAdjFrameEnable(1);
        completedAtEnable=m->GetPerceptionExecuteCount();
      }
      std::cout<<"TEST enable adjustment after real FI confirmation"<<std::endl;
    }
  if(testCase=="no-space") {
    if(enabled) {
      for(uint32_t index=1;index<7;++index) {
        auto peer=g_perceptionSatmacs.at(index);
        int slot=peer->perception_slot_num_;
        NS_ABORT_MSG_IF(peer->m_perceptionResourceState!=TdmaSatmac::PerceptionResourceState::RESERVED || slot<int((index-1)*5) || slot>=int(index*5),"blocker layout changed");
        auto tag=m->collected_fi_->slot_describe[slot];
        NS_ABORT_MSG_IF(tag.sti!=peer->global_sti || tag.resource_demand_type!=RESOURCE_DEMAND_PERCEPTION,"blocker missing from real FI");
      }
      int busy=0,extended=0;
      for(int i=0;i<64;++i) {auto tag=m->collected_fi_->slot_describe[i];busy+=tag.busy!=SLOT_FREE;extended+=tag.busy!=SLOT_FREE || tag.count_3hop!=0;}
      NS_ABORT_MSG_IF(busy/64.0>m->frameadj_cut_ratio_ths_ || extended/64.0>m->frameadj_cut_ratio_ehs_,"not a low-utilization test");
      NS_ABORT_MSG_IF(m->SelectFrontHalfPerceptionBlock(5)!=-1,"unexpected migration candidate");
      NS_ABORT_MSG_IF(m->m_frame_len!=64 || m->perception_slot_num_!=oldStart || !m->IsLocalPerceptionResourceValid() || m->m_perceptionMoveStartSlot!=-1,"old block lost or unsafe shrink");
      ++noSpaceChecks;
    }
    if(Simulator::Now()<Seconds(8.9)) Simulator::Schedule(MicroSeconds(100), &Observe);
    else {
      NS_ABORT_MSG_IF(!enabled || noSpaceChecks==0 || m->GetPerceptionExecuteCount()<=completedAtEnable || m->GetPerceptionInterruptedCount()!=0,"old block did not continue serving");
      noSpaceVerified=true;
      std::cout<<"TEST no-space verified: no candidate; old block retained; frame=64; completedSinceEnable="<<m->GetPerceptionExecuteCount()-completedAtEnable
               <<" checks="<<noSpaceChecks<<" interrupted="<<m->GetPerceptionInterruptedCount()<<std::endl;
    }
    return;
  }
  if(m->m_perceptionMoveAdvertised) announced=true;
  if(enabled && m->m_perceptionResourceState==TdmaSatmac::PerceptionResourceState::RESERVED && m->perception_slot_num_!=oldStart)
    {
      NS_ABORT_MSG_IF(!announced || m->perception_slot_num_<0 || m->perception_slot_num_+5>32,"invalid switch");
      if(!moved) {
        for(int i=oldStart;i<oldStart+5;++i) NS_ABORT_MSG_IF(m->collected_fi_->slot_describe[i].sti==m->global_sti,"old owner not released");
        NS_ABORT_MSG_IF(!m->IsLocalPerceptionResourceValid(),"new block invalid");
        std::cout<<"TEST switch verified: old claim released, front-half block valid"<<std::endl;
      }
      moved=true;
    }
  if(enabled && m->m_frame_len==32) {NS_ABORT_MSG_IF(!moved,"shrink before move");shrunk=true;}
  if(Simulator::Now()<Seconds(8.9)) Simulator::Schedule(MicroSeconds(100), &Observe);
  else {
    auto peer=g_perceptionSatmacs.at(1);
    NS_ABORT_MSG_IF(!moved || !shrunk || peer->m_frame_len!=32,"nodes did not converge to 32 slots");
    for(int i=m->perception_slot_num_;i<m->perception_slot_num_+5;++i)
      NS_ABORT_MSG_IF(peer->collected_fi_->slot_describe[i].sti!=m->global_sti ||
                      peer->collected_fi_->slot_describe[i].resource_demand_type!=RESOURCE_DEMAND_PERCEPTION,
                      "peer did not learn new block through FI");
    NS_ABORT_MSG_IF(m->GetPerceptionInterruptedCount()!=0,"task interrupted during test");
    std::cout<<"TEST peer FI verified; requests="<<m->GetPerceptionRequestCount()
             <<" completed="<<m->GetPerceptionExecuteCount()<<" timeout="<<m->GetPerceptionDropTimeoutCount()
             <<" interrupted="<<m->GetPerceptionInterruptedCount()<<std::endl;
  }
}
static void StartTest ()
{
  NS_ABORT_MSG_IF(g_perceptionSatmacs.size()!=(testCase=="success"?2:7),"unexpected node count");
  for(auto m:g_perceptionSatmacs) NS_ABORT_MSG_IF(m->node_state_!=NODE_WORK_FI || m->m_frame_len!=64,"BS not ready at test start");
  if(testCase=="no-space") {
    for(uint32_t i=1;i<7;++i) BlockerDemand(i);
    Simulator::Schedule(MilliSeconds(500),&Demand);
    Simulator::Schedule(MilliSeconds(500),&Observe);
  } else {Demand();Observe();}
}

// Feedback-only integration test: 50 sensing slots + 6 BS in front half of 128.
// No feedback counters or neighbor tables are injected.
static bool feedbackCase=false, feedbackReady=false, feedbackPassed=false;
static Ptr<Socket> feedbackSocket;
static uint64_t lastSendFrame=UINT64_MAX;
static int lastFeedbackFrame=128;
static bool witnessedPending=false;
static void FeedbackDemand(uint32_t i, bool first)
{
  if(Simulator::Now()>=Seconds(9)) return;
  auto m=g_perceptionSatmacs.at(i);
  NS_ABORT_MSG_IF(!m->RequestPerception(10), "feedback setup request rejected");
  if(first) {
    m->UpdateLocalPerceptionSlot();
    NS_ABORT_MSG_IF(m->m_perceptionClaimPrepared || !m->IsPerceptionBlockAvailable(i*10,10),"front block unavailable");
    m->perception_slot_num_=i*10;
  }
  Simulator::Schedule(MilliSeconds(100),&FeedbackDemand,i,false);
}
static void FeedbackSend()
{
  if(Simulator::Now()>=Seconds(9)) return;
  auto p=Create<Packet>(100); BsmTimeTag t;
  t.setSendingTimeUs(static_cast<uint32_t>(Simulator::Now().GetMicroSeconds()));
  p->AddPacketTag(t);
  NS_ABORT_MSG_IF(feedbackSocket->Send(p)<0,"UDP send failed");
}
static void FeedbackObserve()
{
  auto m=g_perceptionSatmacs.at(5);
  if(Simulator::Now()<Seconds(2)) {
    // Change only not-yet-declared BS candidates; normal REQUEST/FI confirmation follows.
    for(uint32_t i=0;i<6;++i) {
      auto n=g_perceptionSatmacs.at(i);
      if(n->node_state_==NODE_WAIT_REQUEST) n->slot_num_=52+i;
    }
  }
  if(feedbackReady) {
    int busy=0,extended=0;bool cut=true;
    for(int i=0;i<m->m_frame_len;++i) {
      auto t=m->collected_fi_->slot_describe[i];
      busy+=t.busy!=SLOT_FREE;extended+=t.busy!=SLOT_FREE || t.count_3hop!=0;
      if(i>=m->m_frame_len/2 && t.busy!=SLOT_FREE) cut=false;
    }
    if(m->m_frame_len==128) {
      NS_ABORT_MSG_IF(busy<=51 || busy>64 || extended>102 || !cut,"feedback-only layout not satisfied");
      if(m->m_feedbackShrinkPending) witnessedPending=true;
    }
    static int64_t lastWindow=-1;
    const auto metrics=m->GetLocalFeedbackMetrics();
    auto w=metrics.communicationWindowStart.GetSeconds();
    if(static_cast<int64_t>(w)!=lastWindow) {
      lastWindow=w;
      std::cout<<"TEST feedback window="<<w<<" samples="<<metrics.communicationSamples
               <<" delayMs="<<metrics.communicationAccessDelay.GetMilliSeconds()
               <<" streak="<<m->m_feedbackShrinkStreak<<" pending="<<m->m_feedbackShrinkPending<<std::endl;
    }
    if(m->m_frame_len!=lastFeedbackFrame) {
      NS_ABORT_MSG_IF(testCase=="feedback-control" || lastFeedbackFrame!=128 || m->m_frame_len!=64 || !witnessedPending,"unexpected frame change");
      feedbackPassed=true;
      std::cout<<"TEST t="<<Simulator::Now().GetSeconds()<<" feedback-only shrink verified: 128->64; original occupancy branch excluded"<<std::endl;
      // Stop this observation after first shrink: peer propagation is outside this branch test.
      return;
    }
    // Phase-controlled real packets: 40ms after BS => ~88ms waiting at frame128.
    // Control sends 110ms after BS => ~18ms, with identical resource layout.
    uint64_t frame=Simulator::Now().GetMicroSeconds()/128000;
    if(m->slot_count_==m->slot_num_ && frame!=lastSendFrame) {
      lastSendFrame=frame;
      Simulator::Schedule(MilliSeconds(testCase=="feedback-control"?110:40),&FeedbackSend);
    }
  }
  if(Simulator::Now()<Seconds(8.9)) Simulator::Schedule(MicroSeconds(100),&FeedbackObserve);
  else if(testCase=="feedback-control") {
    NS_ABORT_MSG_IF(!feedbackReady || m->m_frame_len!=128 || witnessedPending,"control failed");
    feedbackPassed=true;std::cout<<"TEST control verified: low delay, no shrink"<<std::endl;
  }
}
static void FeedbackSetup()
{
  for(uint32_t i=0;i<6;++i) {
    auto m=g_perceptionSatmacs.at(i);
    NS_ABORT_MSG_IF(m->node_state_!=NODE_WORK_FI || m->slot_num_<50 || m->slot_num_>=64,"BS setup failed");
  }
  for(uint32_t i=0;i<5;++i) FeedbackDemand(i,true);
  Simulator::Schedule(MilliSeconds(500), [](){
    for(uint32_t i=0;i<5;++i) NS_ABORT_MSG_IF(g_perceptionSatmacs[i]->m_perceptionResourceState!=TdmaSatmac::PerceptionResourceState::RESERVED || g_perceptionSatmacs[i]->perception_slot_num_!=int(i*10),"sensing setup failed");
    feedbackSocket=Socket::CreateSocket(allNodesCon.Get(5),TypeId::LookupByName("ns3::UdpSocketFactory"));
    feedbackSocket->BindToNetDevice(tdmaDataDevices.Get(5));
    feedbackSocket->SetAllowBroadcast(true);feedbackSocket->Bind();
    feedbackSocket->Connect(InetSocketAddress(Ipv4Address("10.1.255.255"),9999));
    feedbackReady=true;g_perceptionSatmacs[5]->SetAdjFrameEnable(1);
    NS_ABORT_MSG_IF(g_perceptionSatmacs[5]->frameadj_cut_ratio_ths_!=0.4 || g_perceptionSatmacs[5]->frameadj_cut_ratio_ehs_!=0.6,"original thresholds changed; test must be reviewed");
    std::cout<<"TEST feedback layout ready: 50 sensing slots + 6 BS, back half free"<<std::endl;
    std::cout<<"TEST controlled UDP packets use PHY access-delay sampling; normal BSM Tx/Rx counters do not include this traffic"<<std::endl;
  });
}
int main(int argc,char** argv)
{
  // Only the test case is configurable; production-example arguments are not forwarded.
  CommandLine cmd;cmd.AddValue("testCase","success, no-space, feedback-shrink, feedback-control",testCase);cmd.Parse(argc,argv);
  NS_ABORT_MSG_IF(testCase!="success" && testCase!="no-space" && testCase!="feedback-shrink" && testCase!="feedback-control","unknown testCase");
  scenarioMode="small-static";numVeh=testCase=="success"?2:7;simTime=10;smallStaticNodeSpacingMeters=testCase=="success"?40:10;
  adjFrameEna=0;framelen=64;framelenLow=32;framelenUp=128;
  g_enablePerceptionDemand=false;g_enableAperiodicTraffic=false;slotgroup_ena=false;adj_ena_sg=false;
  feedbackCase=(testCase=="feedback-shrink" || testCase=="feedback-control");
  if(feedbackCase) {
    numVeh=6;smallStaticNodeSpacingMeters=10;framelen=128;
    m_waveInterval=1000; // keep normal BSM traffic sparse; controlled UDP supplies feedback
    Simulator::Schedule(MicroSeconds(500),&FeedbackObserve);
    Simulator::Schedule(Seconds(3),&FeedbackSetup);
  } else Simulator::Schedule(Seconds(testCase=="success"?1:3),&StartTest);
  int result=NormalExampleMain(1,argv);
  if(feedbackCase) {
    NS_ABORT_MSG_IF(!feedbackPassed,"feedback test did not complete");
    std::cout<<"TEST PASS: "<<testCase<<std::endl;return result;
  }
  if(testCase=="no-space") {
    if(!noSpaceVerified) return 1;
    std::cout<<"TEST PASS: no-space preserves old service and prevents shrink"<<std::endl;return result;
  }
  if(!(seeded && enabled && announced && moved && shrunk)) {std::cerr<<"TEST FAIL: incomplete migration/shrink"<<std::endl;return 1;}
  std::cout<<"TEST PASS: real FI claim -> migration -> old release -> 64 to 32"<<std::endl;
  return result;
}
