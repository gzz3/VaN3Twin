# H-SATMAC 感知资源改造说明文档

本文档整理当前工作进度、小 demo 场景、运行方式、验证结果、已知问题和下一步计划。

当前目标是在原有 H-SATMAC 混合通信机制上加入感知资源：

```text
周期性通信：SATMAC / TDMA
非周期性通信：slot-group / CSMA
感知任务：新增独立 PERCEPTION slot
```

核心原则是：尽量保留原通信流程，只在 SATMAC 资源表、FI 信息和调度逻辑中增加感知资源类型。

当前主要验证示例：

```text
scratch/satmac_perception_minimal_demo.cc
```

CARLA radar gRPC 服务：

```text
scratch/radar_perception.py
```

---

## 1. 当前已完成的主要工作

### 1.1 新增感知资源类型

在 SATMAC slot 表中新增 `ResourceDemandType`：

```cpp
RESOURCE_DEMAND_NONE
RESOURCE_DEMAND_COMMUNICATION
RESOURCE_DEMAND_PERCEPTION
```

它和原来的 busy 状态并存：

```text
busy                 表示 slot 是空闲、一跳占用、两跳占用、冲突等
resource_demand_type 表示 slot 被什么业务占用：通信或感知
```

因此两跳邻居占用的感知资源可以表示为：

```text
busy = SLOT_2HOP
resource_demand_type = RESOURCE_DEMAND_PERCEPTION
```

主要修改文件：

```text
contrib/satmac/model/satmac-common.h
contrib/satmac/model/satmac-packet.cc
```

### 1.2 扩展 FI 帧

FI 帧现在可以携带 `resource_demand_type`。节点通过 FI 可以告诉邻居：

```text
某个 slot 被占用
这个 slot 是通信资源还是感知资源
```

发送 FI 时当前采用“临时副本方案”：

```text
发送 FI 前复制一份 slot 表
把本节点感知 slot 写入副本
发送副本
不直接在发送瞬间污染原始 collected_fi_
```

这样对原有通信流程影响较小，当前建议继续保留。

主要修改文件：

```text
contrib/satmac/model/satmac-packet.cc
contrib/satmac/model/tdma-satmac.cc
```

### 1.3 增加感知请求队列和独立感知 slot

`TdmaSatmac` 中已经增加感知请求队列。

当前流程：

```text
应用/demo 产生感知需求
    ↓
RequestPerception()
    ↓
请求进入 SATMAC 感知队列
    ↓
SATMAC 为本节点选择 perception slot
    ↓
perception slot 到来
    ↓
执行一次感知任务
```

感知 slot 的核心变量：

```cpp
int perception_slot_num_;
bool perception_slot_valid_;
```

含义：

```text
perception_slot_num_   当前节点选择的感知 slot 编号
perception_slot_valid_ 当前感知 slot 是否有效
```

感知 slot 不是写死的，而是根据当前资源状态选择。选择时会避开：

```text
本节点通信 slot
本地已知 busy slot
已知感知资源 slot
slot 调整候选
非法 slot
```

主要修改文件：

```text
contrib/satmac/model/tdma-satmac.h
contrib/satmac/model/tdma-satmac.cc
```

### 1.4 增加感知资源生命周期

感知资源不是永久占用。

基本逻辑：

```text
有感知需求时：
    申请或保持 perception slot

感知队列为空后：
    继续保留若干 frame

空闲超过 hold frame 后：
    释放 perception slot
```

这样可以避免“只感知一次却永久占用一个 slot”。

输出中相关字段：

```text
idleFrames
holdFrames
released
```

### 1.5 slot-group 避让感知资源

非周期通信仍然使用 slot-group / CSMA。

slot-group 选择 CSMA window 时，现在会避让感知资源。

注意：slot group 不是“组内有一个 slot 被占用，整个组就不可用”。

当前逻辑是：

```text
一个 slot group 中只要存在至少 2 个连续空闲 slot
就可以开启一个 CSMA window
```

但实际 CSMA window 长度为：

```text
maxFreeSlots = 2  -> 约 1 ms
maxFreeSlots = 3  -> 约 2 ms
maxFreeSlots = 4  -> 约 3 ms
```

因此感知资源会缩短或切碎 CSMA window，但不会直接让整个 slot group 全部失效。

### 1.6 CARLA radar 感知链路

当前小 demo 已经支持通过 gRPC 读取 CARLA radar 数据。

流程：

```text
CARLA 启动
    ↓
radar_perception.py 创建车辆和 radar sensor
    ↓
ns-3 小 demo 连接 gRPC
    ↓
绑定 demoNode / sti / CARLA vehicleId
    ↓
SATMAC 感知 slot 到来
    ↓
ns-3 读取对应 CARLA 车辆的最新 radar 数据
```

`radar_perception.py` 当前支持：

```text
按 50m 间距生成 2/4/N 辆车
打印当前 CARLA 地图名
打印车辆生成位置
自动把 spectator 摄像机移动到第一辆车附近
可选开启 autopilot 动态车辆
可选让 spectator 持续跟随第一辆车
ns-3 结束后自动 Finish 并清理
```

### 1.7 CARLA 车辆位置同步到 ns-3 MobilityModel

当前开启 CARLA 感知后，ns-3 节点位置会跟随 CARLA 车辆相对运动同步。

不需要额外 ns-3 参数，只要：

```bash
--enableCarlaPerception=1
```

同步规则是相对同步，而不是直接复制 CARLA 绝对坐标：

```text
ns3_current = ns3_initial + (carla_current - carla_initial)
```

例如：

```text
CARLA 车辆相对初始位置向前移动 10m
对应 ns-3 节点也相对初始位置移动 10m
```

当前只同步水平 x/y 位移，ns-3 的 z 高度保持不变。

输出示例：

```text
[CARLA-SUMMARY] enabled=1 vehicles=4 stepOk=200 stepFail=0 readOk=353 readFail=0 lastRadarTsMs=10000 lastDetections=... mobilitySync=1 mobilityBindings=4 mobilityUpdates=796 mobilityFailed=0 lastMobilitySyncMs=9950 maxPlanarShiftM=57.80
```

---

## 2. 小 demo 场景统一说明

默认参数：

```text
slotTimeUs = 1000 us
frameLen = 64 slots
frameDuration = 64 ms
phyRate = OfdmRate12MbpsBW10MHz
activeNodeCount = 2
simTime = 2 s
```

demo 会额外创建 `demoNode=0` 作为占位节点。

原因是当前 H-SATMAC 的 slot handler 对 ns-3 node id 0 有特殊早退逻辑，所以有效节点从 `demoNode=1` 开始。

### 2.1 节点 ID 与 STI

`sti` 是 SATMAC 内部节点身份 ID。

当前关系：

```text
demoNode=0 ns3NodeId=0 sti=1  占位，不作为有效节点
demoNode=1 ns3NodeId=1 sti=2  有效节点
demoNode=2 ns3NodeId=2 sti=3  有效节点
demoNode=3 ns3NodeId=3 sti=4  有效节点
demoNode=4 ns3NodeId=4 sti=5  有效节点
```

FI 资源声明、感知资源归属、CARLA 读取映射中都会用到 `sti`。

### 2.2 2 节点场景

有效节点：

```text
demoNode=1 position=(50,  0, 100)
demoNode=2 position=(100, 0, 100)
```

节点距离：

```text
50 m
```

这是最小闭环验证场景，主要用于确认：

```text
周期 TDMA 通信是否正常
非周期 slot-group / CSMA 是否正常
感知 slot 是否执行
CARLA radar 是否能读取
```

### 2.3 4 节点场景

有效节点：

```text
demoNode=1 position=(50,  0, 100)
demoNode=2 position=(100, 0, 100)
demoNode=3 position=(150, 0, 100)
demoNode=4 position=(200, 0, 100)
```

相邻节点距离为 50m，总跨度为 150m。

按照当前默认 60m 邻居判断范围，形成链式拓扑：

```text
node1 <--> node2 <--> node3 <--> node4
```

广播是无线一跳广播，不会自动中继转发。

因此：

```text
node1 可以直接收到 node2
node1 不会直接收到 node3 / node4
node2 可以直接收到 node1 / node3
node3 可以直接收到 node2 / node4
node4 可以直接收到 node3
```

### 2.4 周期性通信配置

周期通信走 SATMAC / TDMA。

默认配置：

```text
packetSize = 200 B
countPerNode = 10
interval = 100 ms
firstNodeStartMs = 1000
nodeStartSpacingMs = 10
```

4 节点中：

```text
node1 start = 1000 ms
node2 start = 1010 ms
node3 start = 1020 ms
node4 start = 1030 ms
```

### 2.5 非周期性通信配置

非周期通信走 slot-group / CSMA。

默认配置：

```text
packetSize = 200 B ~ 1200 B 随机
interval = 50 ms + Exp(mean=50 ms)
firstNodeStartMs = 1050
nodeStartSpacingMs = 30
```

由于发送间隔是随机的，不同运行中 tx 数量可能略有差异。

### 2.6 感知需求配置

当前默认感知需求模式是周期产生：

```text
perceptionDemandMode = periodic
perceptionRequestIntervalMs = 100
```

每个有效节点从不同时间开始产生感知需求：

```text
node1 firstRequestMs = 1100
node2 firstRequestMs = 1160
node3 firstRequestMs = 1220
node4 firstRequestMs = 1280
```

默认情况下，感知需求会持续产生到仿真结束前。

因此仿真尾部可能出现：

```text
pending=1
```

这通常不是错误，而是最后一个请求进入队列后，还没等到下一次感知 slot，仿真就结束了。

---

## 3. 运行方式

### 3.1 编译小 demo

如果普通编译因为 ccache 写入权限失败，可以禁用 ccache：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
CCACHE_DISABLE=1 ./ns3 build scratch/satmac_perception_minimal_demo
```

### 3.2 不启动 CARLA：纯 ns-3 快速验证

2 节点：

```bash
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --activeNodeCount=2
```

4 节点：

```bash
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --activeNodeCount=4
```

延长运行时间：

```bash
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --activeNodeCount=4 --simTime=10
```

查看缺包细节：

```bash
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --activeNodeCount=4 --printMissingPackets=1
```

### 3.3 启动 CARLA：静态车辆感知验证

终端 1：启动 CARLA。

```bash
cd /home/v2x/CARLA_0.9.12
./CarlaUE4.sh -quality-level=Low
```

终端 2：启动 radar gRPC 服务。

2 辆车：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
/home/v2x/miniconda3/envs/msvan3t_carla/bin/python3 scratch/radar_perception.py --town Town06 --num-vehicles=2 --grpc-port=1337
```

4 辆车：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
/home/v2x/miniconda3/envs/msvan3t_carla/bin/python3 scratch/radar_perception.py --town Town06 --num-vehicles=4 --grpc-port=1337
```

终端 3：运行 ns-3。

2 节点：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --enableCarlaPerception=1 --activeNodeCount=2
```

4 节点：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --enableCarlaPerception=1 --activeNodeCount=4
```

### 3.4 启动 CARLA：动态车辆感知验证

动态车辆由 `radar_perception.py` 中的 CARLA Traffic Manager 控制。

终端 2 改为：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
/home/v2x/miniconda3/envs/msvan3t_carla/bin/python3 scratch/radar_perception.py --town Town06 --num-vehicles=4 --grpc-port=1337 --autopilot --spectator-follow-every-tick
```

终端 3 建议多跑几秒：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --enableCarlaPerception=1 --activeNodeCount=4 --simTime=10
```

动态模式下，ns-3 MobilityModel 会自动跟随 CARLA 车辆相对位置变化。

### 3.5 正式示例的小规模通信验证

`scratch/v2x_communication_example.cc` 当前新增了小规模静态场景入口。

默认不加参数时仍然保持原正式示例的大规模 trace 模式：

```bash
./build/scratch/ns3-dev-v2x_communication_example-debug
```

如果只想快速验证正式示例里的周期 TDMA 通信和非周期 slot-group/CSMA 通信，可以使用：

```bash
CCACHE_DISABLE=1 ./ns3 build scratch/v2x_communication_example
./build/scratch/ns3-dev-v2x_communication_example-debug --scenarioMode=small-static --numVeh=4 --simTime=5
```

含义：

```text
scenarioMode=small-static  不读取 200/400/600 节点 trace，自动生成小规模静态节点
numVeh=4                   生成 4 个车辆节点
simTime=5                  运行 5 秒
```

默认小规模节点按一条直线摆放：

```text
node0: (0,   0, 100)
node1: (50,  0, 100)
node2: (100, 0, 100)
node3: (150, 0, 100)
```

也可以调整间距和车道数：

```bash
./build/scratch/ns3-dev-v2x_communication_example-debug --scenarioMode=small-static --numVeh=20 --simTime=10 --smallStaticNodeSpacingMeters=50 --smallStaticLaneCount=2
```

如果想在正式示例的小规模场景中启用感知请求，但暂时不接 CARLA，可以使用：

```bash
./build/scratch/ns3-dev-v2x_communication_example-debug --scenarioMode=small-static --numVeh=2 --simTime=5 --enablePerceptionDemand=1
```

或者 4 节点：

```bash
./build/scratch/ns3-dev-v2x_communication_example-debug --scenarioMode=small-static --numVeh=4 --simTime=5 --enablePerceptionDemand=1
```

当前正式示例的感知请求默认配置为：

```text
enablePerceptionDemand=0  默认关闭
perceptionFirstDelayMs=1100
perceptionIntervalMs=100
```

含义：

```text
1.1s 时开始产生感知需求
之后每 100ms 产生一次
每个节点都会通过 BsmApplication 调用 SATMAC 的 RequestPerception()
perception slot 到来后执行感知回调
当前正式示例阶段暂时不读取 CARLA，只统计感知请求/执行情况
```

重点查看最终输出：

```text
PerceptionSummary:
satmacNodes
validSlots
requests
accepted
executed
pending
dropFull
dropTimeout
avgWaitUs
```

正式示例还会输出一行感知资源正确性检查：

```text
PerceptionResourceCheck:
nodes
validSlots
duplicatePerceptionSlots
localCommPercConflicts
localPerceptionMarked
knownMin
knownMax
knownCompleteNodes
slotGroupAvoidsMarkedPerception
result
```

其中：

```text
duplicatePerceptionSlots       不同节点本地感知 slot 是否重复
localCommPercConflicts         本节点通信 slot 和感知 slot 是否冲突
localPerceptionMarked          有多少本地感知 slot 已在本地 slot 表标成 PERCEPTION
knownMin / knownMax            每个节点本地 slot 表中已知感知资源数量的最小/最大值
knownCompleteNodes             有多少节点已经知道全部有效感知资源
slotGroupAvoidsMarkedPerception 如果感知 slot 已标成 PERCEPTION，slot-group 会避让该 slot
result                         当前检查是否通过
```

4 节点、40m 间距的小规模验证中，理想结果类似：

```text
PerceptionResourceCheck: nodes=4 validSlots=4 duplicatePerceptionSlots=0 localCommPercConflicts=0 localPerceptionMarked=4 knownMin=4 knownMax=4 knownCompleteNodes=4 slotGroupAvoidsMarkedPerception=1 result=PASS
```

目前这一步已经把“感知请求 + SATMAC 感知 slot 执行统计”接入正式示例。CARLA radar 读取还没有接入正式示例。

---

## 4. 关键输出解释

### 4.1 CARLA 相关输出

```text
[CARLA-MAP] name=Carla/Maps/Town06
```

表示当前 CARLA 地图。

```text
[CARLA-VEHICLE] id=128 index=0 location=(x=586.81, y=-10.06, z=0.30) yawDeg=-179.58 autopilot=1 radar=attached
```

表示 CARLA 创建了车辆，并挂载 radar。

```text
[CARLA-SPECTATOR] result=ok followVehicleId=128 location=(...)
```

表示 CARLA 观察视角已移动到第一辆车附近。

默认输出中不再逐条打印 `[CARLA-BIND]`、`[SCENE-BIND]` 和 `[CARLA-READ]`。这些属于详细验证日志，当前先隐藏。

默认主要通过 `[CARLA-SUMMARY]` 判断 CARLA 链路：

```text
vehicles=4
readFail=0
mobilitySync=1
mobilityFailed=0
```

这些字段正常时，表示 ns-3 已绑定 CARLA 车辆，感知 slot 到来时也能成功读取 radar 数据。

```text
[CARLA-FINISH] result=ok
```

表示 ns-3 仿真结束后，成功通知 `radar_perception.py` 收尾。

### 4.2 CARLA 与 Mobility 同步输出

```text
[CARLA-SUMMARY] enabled=1 vehicles=4 stepOk=200 stepFail=0 readOk=353 readFail=0 lastRadarTsMs=10000 lastDetections=... mobilitySync=1 mobilityBindings=4 mobilityUpdates=796 mobilityFailed=0 lastMobilitySyncMs=9950 maxPlanarShiftM=57.80
```

含义：

```text
enabled=1              已开启 CARLA 感知
vehicles=4             绑定了 4 辆 CARLA 车
stepFail=0             CARLA tick 没有失败
readFail=0             radar 读取没有失败
mobilitySync=1         已开启 ns-3 mobility 同步
mobilityBindings=4     4 个 ns-3 节点绑定到 4 辆 CARLA 车
mobilityUpdates=796    节点位置更新次数
mobilityFailed=0       同步失败次数
lastMobilitySyncMs=9950 最后同步时间
maxPlanarShiftM=57.80  最大水平移动距离
```

### 4.3 感知资源输出

```text
[PERCEPTION-SUMMARY] mode=DEDICATED demandMode=periodic activeNodes=4 expectedRequests=354 requests=354 accepted=354 executed=353 pending=1 dropped=0 droppedFull=0 droppedTimeout=0 released=0 avgWaitMs=15.99 validSlots=4 coveredNodes=4 duplicateSlots=0 commPercConflicts=0 carlaReadOk=1 result=PASS
```

含义：

```text
expectedRequests  理论计划产生的感知需求数
requests          实际产生的感知需求数
accepted          被 SATMAC 接受的需求数
executed          已执行的感知次数
pending           仿真结束时还在队列里的请求数
dropped           总丢弃请求数
droppedFull       队列满导致丢弃数
droppedTimeout    等待超时导致丢弃数
released          感知资源释放次数
avgWaitMs         感知请求平均等待时间
validSlots        仿真结束时仍有效的感知 slot 数
coveredNodes      拥有或曾拥有感知资源的节点数
duplicateSlots    重复感知 slot 数
commPercConflicts 通信 slot 和感知 slot 冲突数
carlaReadOk       CARLA radar 读取是否成功；未开启 CARLA 时为 -1
result            总体结果
```

如果 `pending=1` 发生在仿真尾部，通常是正常现象。

### 4.4 通信输出

周期通信：

```text
[PERIODIC-SUMMARY] tx=40 expectedRx=60 rxInRange=60 missed=0 outOfRangeRx=0 pdr=100.00% txFailed=0 rxAll=60 expectedLinks=6 result=PASS
```

4 节点链式拓扑下，周期通信期望接收 60 次：

```text
6 条有方向一跳链路 × 每节点 10 个周期包 = 60
```

非周期通信：

```text
[APERIODIC-SUMMARY] tx=42 expectedRx=64 rxInRange=62 missed=2 outOfRangeRx=0 pdr=96.88% txFailed=0 rxAll=62 expectedLinks=6 result=WARN
```

少量非周期缺包通常来自 slot-group / CSMA 竞争，包括：

```text
TXING                  接收端正在发送，半双工无法接收
BUSY_DECODING_PREAMBLE 接收端正在处理其他包前导码
```

当前暂时认为这是 CSMA 竞争下的正常现象，不是感知 slot 链路明显错误。

---

## 5. 已验证场景汇总

### 5.1 2 节点纯 ns-3 场景

用途：

```text
快速验证通信 + 感知资源基本链路
```

典型结论：

```text
周期 TDMA 正常
非周期 CSMA 正常
感知请求能执行
FI 感知资源可见
```

### 5.2 4 节点纯 ns-3 场景

用途：

```text
验证链式邻居拓扑、FI 感知资源传播、一跳/两跳资源标记
```

典型结论：

```text
60m 范围内周期包全部正常接收
远距离节点不会被错误计入期望接收
FI 中可以看到 mine / 1hop / 2hop 感知资源
非周期 CSMA 可能出现少量竞争丢包
```

### 5.3 2 节点 CARLA 静态场景

用途：

```text
验证 ns-3 感知 slot 到来时能通过 gRPC 读取 CARLA radar
```

典型结论：

```text
2 个 ns-3 节点绑定 2 辆 CARLA 车
CARLA-SUMMARY readFail=0
PERCEPTION-SUMMARY carlaReadOk=1
```

### 5.4 4 节点 CARLA 静态场景

用途：

```text
验证 4 个 ns-3 节点与 4 辆 CARLA 车的初始场景一致性
```

默认重点看：

```text
CARLA-SUMMARY vehicles=4 readFail=0 mobilityFailed=0
PERCEPTION-SUMMARY carlaReadOk=1
```

### 5.5 4 节点 CARLA 动态场景

用途：

```text
验证 CARLA 动态车辆、ns-3 mobility 同步、动态 radar 读取
```

一次 10s 运行结果：

```text
[PERIODIC-SUMMARY] ... result=PASS
[APERIODIC-SUMMARY] ... result=PASS/WARN
[CSMA-SUMMARY] ...
[CARLA-SUMMARY] enabled=1 vehicles=4 ... mobilitySync=1 mobilityFailed=0 maxPlanarShiftM=57.80
[PERCEPTION-SUMMARY] ... expectedRequests=354 requests=354 accepted=354 executed=353 pending=1 dropped=0 ... result=PASS
[CARLA-FINISH] result=ok
```

说明：

```text
4 个 CARLA 车辆位置成功同步到 ns-3
同步失败次数为 0
车辆最大水平移动约 57.8m
感知请求基本全部执行，尾部剩 1 个 pending 属于仿真结束时刻问题
通信、感知、CARLA 读取链路均通过检查
```

---

## 6. 当前已知问题与注意事项

### 6.1 非周期通信少量丢包

4 节点场景下，非周期 slot-group / CSMA 可能出现少量丢包。

当前定位结果显示，主要原因是：

```text
短 CSMA window
非周期包大小随机到 1200B
半双工冲突
前导码竞争
隐藏终端类竞争场景
```

验证对比显示：

```text
关闭感知后仍可能丢非周期包
固定小包 200B 后丢包明显消失
```

因此当前不认为这是感知链路错误。

### 6.2 动态场景下的接收范围检查还比较粗

当前 `[CHECK-RANGE-RX]` 更适合静态场景。

动态场景中，节点位置会随 CARLA 变化。严格来说，应该记录每个包发送时刻的发送端/接收端距离。

当前还没有做到逐包动态距离判断。

### 6.3 小 demo 还不是正式 200 节点实验

当前小 demo 的目标是快速验证链路，不是最终性能实验。

它已经覆盖：

```text
TDMA 周期通信
CSMA 非周期通信
感知 slot 分配
FI 感知资源声明
CARLA radar 读取
CARLA mobility 同步
```

但正式实验仍需要接入：

```text
scratch/v2x_communication_example.cc
```

---

## 7. 下一步计划

### 7.1 稳定动态小 demo 输出

目标：

```text
让 4 节点动态 CARLA 场景成为快速回归测试用例
```

建议补充：

```text
逐包发送时的动态距离记录
动态场景下 expectedRx / actualRx 更准确判断
```

### 7.2 增加 CSMA window 统计

目标：

```text
量化感知资源是否压缩非周期 CSMA 可用窗口
```

建议统计：

```text
slot-group window 开启次数
1ms / 2ms / 3ms window 数量
非周期丢包发生时对应的 PHY drop reason
```

### 7.3 接入正式 v2x_communication_example.cc

在小 demo 稳定后，再把感知链路接入正式示例。

建议分阶段：

```text
1. 只接感知请求产生，不接 CARLA
2. 接感知 slot 执行统计
3. 接 CARLA radar 读取
4. 接正式场景位置同步
5. 做有/无感知对比实验
```

### 7.4 最终实验对比

后续可以形成三类对比：

```text
无感知资源
固定/周期感知资源
按需感知资源
```

观察指标：

```text
周期通信 PDR / 延迟
非周期通信 PDR / 延迟 / CSMA 碰撞
感知请求等待时间
感知执行成功率
感知资源占用率
FI 感知资源传播情况
```

---

## 8. 当前推荐测试命令

最常用的 4 节点动态 CARLA 验证：

终端 1：

```bash
cd /home/v2x/CARLA_0.9.12
./CarlaUE4.sh -quality-level=Low
```

终端 2：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
/home/v2x/miniconda3/envs/msvan3t_carla/bin/python3 scratch/radar_perception.py --town Town06 --num-vehicles=4 --grpc-port=1337 --autopilot --spectator-follow-every-tick
```

终端 3：

```bash
cd /home/v2x/VaN3Twin/ns-3-dev
./build/scratch/ns3-dev-satmac_perception_minimal_demo-debug --enableCarlaPerception=1 --activeNodeCount=4 --simTime=10
```

重点检查：

```text
[PERIODIC-SUMMARY] result 是否为 PASS
[APERIODIC-SUMMARY] result 是否为 PASS/WARN
[CARLA-SUMMARY]    readFail 和 mobilityFailed 是否为 0
[PERCEPTION-SUMMARY] result 是否为 PASS
[CARLA-FINISH]     result 是否为 ok
```
