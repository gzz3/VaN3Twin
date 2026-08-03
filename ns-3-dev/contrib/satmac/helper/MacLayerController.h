#ifndef MAC_LAYER_CONTROLLER_H
#define MAC_LAYER_CONTROLLER_H

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/random-variable-stream.h"
#include "ns3/wifi-mac-header.h"
#include "ns3/wifi-net-device.h"

namespace ns3 {

class MacLayerController : public Object
{
public:
  static TypeId GetTypeId (void);
  static void ResetDebugCounters (void);
  static uint64_t GetTdmaToCsmaAperiodicTransferCount (void);

  MacLayerController ();

  void Initialize (Ptr<WifiNetDevice> tdmaDevice, Ptr<WifiNetDevice> csmaDevice, Ptr<Node> node);
  void SwitchToDevice (Ptr<WifiNetDevice> device);
  void CheckAndSwitch ();
  void ScheduleDeviceCheck (Time interval);

  Ptr<WifiNetDevice> GetTdmaDevice () const;
  Ptr<WifiNetDevice> GetCsmaDevice () const;
  Ptr<Node> GetNodePtr () const;
  Ptr<WifiNetDevice> GetCurrentDevice () const;

  void EnableDevice (Ptr<WifiNetDevice> device);
  void DisableDevice (Ptr<WifiNetDevice> device);
  void TransBsmPacket (Ptr<const Packet> pkt, WifiMacHeader hdr);

private:
  Time GetRandomTimeDelay ();
  void TransferPackets (Ptr<WifiNetDevice> fromDevice, Ptr<WifiNetDevice> toDevice);
  bool SomeMacLayerCondition ();

  Ptr<WifiNetDevice> m_tdmaDevice;
  Ptr<WifiNetDevice> m_csmaDevice;
  Ptr<WifiNetDevice> m_currentDevice;
  Ptr<Node> m_node;
  Ptr<UniformRandomVariable> m_transferDelayRv;
};

} // namespace ns3

#endif // MAC_LAYER_CONTROLLER_H
