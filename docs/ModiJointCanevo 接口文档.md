# ModiJointCanevo 接口文档

## 目录

- [1. 概述](#1-概述)
- [2. 数据类型](#2-数据类型)
  - [2.1 CanEvoError — 错误码枚举](#21-canevoerror--错误码枚举)
  - [2.2 CanEvoMode — 工作模式枚举](#22-canevomode--工作模式枚举)
  - [2.3 CanEvoServoState — 伺服状态机枚举](#23-canevoservostate--伺服状态机枚举)
  - [2.4 CanEvoFault — 故障码枚举](#24-canevofault--故障码枚举)
  - [2.5 CanEvoWarn — 警告码枚举](#25-canevowarn--警告码枚举)
  - [2.6 JointStatus — 关节状态结构体](#26-jointstatus--关节状态结构体)
  - [2.7 TaskConfig — 任务配置结构体](#27-taskconfig--任务配置结构体)
- [3. 常量定义](#3-常量定义)
- [4. modi_bus_canevo 接口列表](#4-modi_bus_canevo-接口列表)
  - [4.1 构造与生命周期](#41-构造与生命周期)
  - [4.2 总线控制](#42-总线控制)
  - [4.3 实时控制循环](#43-实时控制循环)
  - [4.4 超时配置](#44-超时配置)
  - [4.5 modi_node_canevo 公共节点接口](#45-modi_node_canevo-公共节点接口)
  - [4.6 modi_tool_io_canevo 工具 IO 接口](#46-modi_tool_io_canevo-工具-io-接口)
- [5. modi_joint_canevo 接口列表](#5-modi_joint_canevo-接口列表)
  - [5.1 构造与生命周期](#51-构造与生命周期)
  - [5.2 PDO 实时控制（非阻塞）](#52-pdo-实时控制非阻塞)
  - [5.3 状态读取（非阻塞）](#53-状态读取非阻塞)
  - [5.4 控制字控制（非阻塞）](#54-控制字控制非阻塞)
  - [5.5 状态查询辅助（非阻塞，从PDO缓存读取）](#55-状态查询辅助非阻塞从pdo缓存读取)
  - [5.6 状态查询辅助（阻塞，通过SDO读取）](#56-状态查询辅助阻塞通过sdo读取)
  - [5.7 SDO 设备信息（阻塞，Index 0x00）](#57-sdo-设备信息阻塞index-0x00)
  - [5.8 SDO 关节参数（阻塞，Index 0x01）](#58-sdo-关节参数阻塞index-0x01)
  - [5.9 SDO 控制器参数（阻塞，Index 0x07）](#59-sdo-控制器参数阻塞index-0x07)
  - [5.10 SDO 编码器及摩擦参数、力矩系数（阻塞，Index 0x08 / 0x1F）](#510-sdo-编码器及摩擦参数力矩系数阻塞index-0x08--0x1f)
  - [5.11 SDO PP 模式轮廓参数（阻塞，Index 0x21）](#511-sdo-pp-模式轮廓参数阻塞index-0x21)
  - [5.12 SDO 关节实际状态（阻塞，Index 0x20，只读）](#512-sdo-实际量阻塞index-0x20只读)
  - [5.13 SDO 控制字操作（阻塞）](#513-sdo-控制字操作阻塞)
- [6. PDO 映射方案](#6-pdo-映射方案)
- [7. 对象字典索引参考](#7-对象字典索引参考)
- [8. 典型用法](#8-典型用法)
- [9. 注意事项](#9-注意事项)

---

## 1. 概述

`modi_bus_canevo`、`modi_node_canevo`、`modi_joint_canevo` 和
`modi_tool_io_canevo` 是基于 CanEvo V1.2.4 CAN-FD 协议的 x86
(Linux/SocketCAN) 平台 C++ SDK。

采用 **Bus + Node + Capability** 分层架构：
- `modi_bus_canevo`：总线管理类，对应一条 SocketCAN 接口（如 can0），负责收发线程管理和 SYNC 广播
- `modi_node_canevo`：通用节点基类，负责节点绑定、公共设备信息读取和基础 SDO 访问
- `modi_joint_canevo`：关节能力类，对应一个关节节点，负责 PDO 实时控制和关节 SDO 配置诊断
- `modi_tool_io_canevo`：工具 IO 能力类，对应工具 IO 节点，负责供电、AI、DI、DO 的 SDO 访问

`modi_joint_canevo` 和 `modi_tool_io_canevo` 都继承
`modi_node_canevo`。继承只复用公共节点能力，不负责自动识别设备类型；
设备类型需要通过节点的模块类型或设备能力判断。

所有接口分为两类：
- **Rt 接口（实时接口，Real-time）**：以 `Rt` 前缀命名，包括 PDO 控制、状态读取、控制字控制等。这些接口面向 ControlLoop 实时路径，PDO 通过实时专用 socket 发送并绕开 SDO 发送锁，适用于高频控制循环（建议 200Hz~1000Hz）。典型接口：`RtSetCspTargetPosition()`、`RtGetJointStatus()` 等。
- **Nrt 接口（非实时接口，Non-real-time）**：以 `Nrt` 前缀命名，包括生命周期管理、SDO 配置诊断等。SDO 接口为**同步阻塞调用**，会等待从站应答或超时（默认 100ms），**不应在实时控制循环中调用**。典型接口：`NrtInit()`、`NrtDestroy()`、`NrtGetProtocolVersion()`、`NrtSetMaxSpeed()` 等。

> **接口命名规则**：
> - **Rt 前缀** = Real-time（实时），用于 PDO 相关操作，非阻塞，适合实时循环
> - **Nrt 前缀** = Non-real-time（非实时），用于 SDO 相关操作，阻塞调用，适合初始化/配置阶段

支持的工作模式：CSP(1)、CSV(2)、CST(3)、PP(4)、PV(5)、PT(6)、MIT(7)

公共接口单位约定：
- 位置：**rad**（弧度）
- 速度：**rad/s**
- 加速度/减速度：**rad/s²**
- 电流：**A**（安培）
- 温度：**℃**
- 电压：**V**

> SDK 内部自动完成 rad↔deg、rad/s↔rpm 等单位转换，用户无需关心协议层单位。

---

## 2. 数据类型

### 2.1 CanEvoError — 错误码枚举

SDK 接口返回值统一使用的错误码，底层类型 `int`。

| 枚举名 | 值 | 说明 |
|--------|---:|------|
| `kOk` | 0 | 成功 |
| `kInvalidParam` | -1 | 参数非法（空指针/越界/不合理组合） |
| `kBusNotOpen` | -2 | 总线未打开 |
| `kSendFailed` | -3 | CAN 发送失败 |
| `kSdoTimeout` | -4 | SDO 应答超时 |
| `kSdoAbort` | -5 | SDO 应答式故障（从站返回错误） |
| `kNotInitialized` | -6 | Joint 未初始化 |
| `kNodeNotFound` | -7 | 节点未注册 |
| `kQueueFull` | -8 | 发送队列满 |
| `kRealtimeConfigFailed` | -9 | 实时调度、CPU 亲和性或内存锁定配置失败 |

### 2.2 CanEvoMode — 工作模式枚举

控制字 bit12~bit15 编码的工作模式，底层类型 `uint8_t`。

| 枚举名 | 值 | 说明 |
|--------|---:|------|
| `kCsp` | 1 | 周期同步位置模式 (Cyclic Synchronous Position) |
| `kCsv` | 2 | 周期同步速度模式 (Cyclic Synchronous Velocity) |
| `kCst` | 3 | 周期同步转矩模式 (Cyclic Synchronous Torque) |
| `kPp` | 4 | 轮廓位置模式 (Profile Position) |
| `kPv` | 5 | 轮廓速度模式 (Profile Velocity) |
| `kPt` | 6 | 轮廓转矩模式 (Profile Torque) |
| `kMit` | 7 | MIT 控制模式 |

### 2.3 CanEvoServoState — 伺服状态机枚举

状态字 bit0~bit3 编码的伺服状态机状态，底层类型 `uint8_t`。

| 枚举名 | 值 | 说明 |
|--------|-----:|------|
| `kInit` | 0x00 | 初始化 |
| `kDisabled` | 0x01 | 禁止使能 |
| `kReady` | 0x02 | 准备使能 |
| `kRunning` | 0x03 | 运行（伺服使能） |
| `kQuickStop` | 0x04 | 快速停机 |
| `kFaultReact` | 0x06 | 故障响应 |
| `kFault` | 0x07 | 故障 |
| `kInitFault` | 0x08 | 初始化故障 |

### 2.4 CanEvoFault — 故障码枚举

对象字典 0x0008 故障码定义，底层类型 `uint16_t`。同时用于 EMCY 紧急报文。

| 枚举名 | 值 | 说明 |
|--------|-----:|------|
| `kNone` | 0x0000 | 无故障 |
| `kOverCurrent` | 0x2130 | 相电流过流 |
| `kBusOverVolt` | 0x3210 | 总线过压 |
| `kBusUnderVolt` | 0x3220 | 总线欠压 |
| `kMotorOverload` | 0x3230 | 电机过载 |
| `kPhaseLoss` | 0x3331 | 电机动力线缺相 |
| `kOverTemp` | 0x4310 | 关节过温保护 |
| `kUnderTemp` | 0x4320 | 关节低温保护 |
| `kParamStorage` | 0x5520 | 硬件参数存储错误 |
| `kBrake` | 0x7110 | 抱闸异常 |
| `kMotorStall` | 0x7121 | 电机堵转保护 |
| `kEncoder1` | 0x7303 | 编码器1错误 |
| `kEncoder2` | 0x7304 | 编码器2错误 |
| `kEnc1Battery` | 0x7385 | 多圈编码器1电池低电压 |
| `kEnc2Battery` | 0x7386 | 多圈编码器2电池低电压 |
| `kComm` | 0x8100 | 通讯错误 |
| `kOverSpeed` | 0x8400 | 超过最大速度 |
| `kFollowError` | 0x8611 | 跟随误差过大 |
| `kCurrentSensor` | 0xFF00 | 电流传感器故障 |
| `kEncZLoss` | 0xFF01 | 编码器Z信号丢失 |
| `kPeakOverload` | 0xFF02 | 关节峰值电流过载 |
| `kHwShort` | 0xFF03 | 硬件短路保护 |
| `kHall` | 0xFF04 | 编码器Hall信号故障 |
| `kSyncError` | 0xFF05 | 同步周期误差过大 |
| `kAngleIdent` | 0xFF06 | 电角度辨识错误 |
| `kTimeout` | 0xFF07 | 伺服程序运行超时 |
| `kFwError` | 0xFF08 | 固件错误 |

### 2.5 CanEvoWarn — 警告码枚举

对象字典 0x0009 警告码定义，底层类型 `uint16_t`。

| 枚举名 | 值 | 说明 |
|--------|-----:|------|
| `kNone` | 0x0000 | 无警告 |
| `kPcbHighTemp` | 0x2101 | PCB高温 |
| `kMotorHighTemp` | 0x2102 | 电机高温 |
| `kGearHighTemp` | 0x2103 | 减速器高温 |
| `kPhaseOverload` | 0x2201 | 相电流过载 |
| `kSpeedHigh` | 0x2301 | 速度过高 |
| `kPosLimit` | 0x2401 | 位置超过限制值 |
| `kFlashErase` | 0x2601 | Flash擦除次数过高 |
| `kVoltHigh` | 0x2701 | 供电电压高 |
| `kVoltLow` | 0x2702 | 供电电压低 |

### 2.6 JointStatus — 关节状态结构体

存储从 TxPDO0 解析出的关节状态数据，所有物理量均为工程单位。

| 字段名 | 类型 | 单位 | 说明 |
|--------|------|------|------|
| `statusword` | `uint16_t` | — | 原始状态字（16bit） |
| `actual_pos` | `float` | rad | 实际位置 |
| `actual_vel` | `float` | rad/s | 实际速度 |
| `actual_cur` | `float` | A | 实际转矩电流 |
| `actual_acc` | `float` | rad/s² | 实际加速度 |
| `bus_voltage` | `float` | V | 母线电压（raw×0.01） |
| `pcb_temp` | `float` | ℃ | PCB温度（raw×0.1） |
| `motor_temp` | `float` | ℃ | 电机温度（raw×0.1） |

### 2.7 TaskConfig — 任务配置结构体

用于配置实时控制循环线程和Rx线程的参数。

| 字段名 | 类型 | 单位 | 默认值 | 说明 |
|--------|------|------|--------|------|
| `sync_period_us` | `int` | μs | 5000 | 同步周期（微秒）|
| `cpu_affinity` | `int` | — | 2 | CPU亲和性（绑定到指定CPU核心编号）|
| `sched_policy` | `int` | — | `SCHED_FIFO` | Rx 线程调度策略|
| `sched_priority` | `int` | — | 90 | Rx 线程调度优先级|

> **说明**：
> - `sync_period_us` 会在 `modi_joint_canevo::NrtInit()` 时通过 SDO
>   写入关节（0x00/0x0F）；工具 IO 初始化不会写入该对象
> - Rx 线程会尽力使用 `sched_policy`、`sched_priority` 和
>   `cpu_affinity`；缺少权限时会降级或打印警告，SDK 不创建用户控制循环线程
> - CPU 亲和性对实时性能至关重要，建议绑定到隔离的 CPU 核心
> - 实时 RxPDO 发送默认开启 SocketCAN 本地回环。本机用 `candump -L can0` 可同时记录
>   目标帧和反馈帧。主接收套接字过滤 RxPDO，回环不会在物理总线上重复发送。
> - SDO 和工具串口透传发送保持关闭本地回环。SYNC 仍由硬件时间戳诊断按需开启回环。
---

## 3. 常量定义

| 常量名 | 值 | 说明 |
|--------|------|------|
| `kCanevoBrakeOpen` | 0xAA55 | 抱闸打开控制字 |
| `kCanevoBrakeClose` | 0xBB66 | 抱闸关闭控制字 |

---

## 4. modi_bus_canevo 接口列表

代表一条 SocketCAN 总线（如 can0），负责管理 SocketCAN socket 生命周期、收包分发、SYNC 广播和实时 PDO 发送路径。多个 Joint 共享同一个 Bus 实例。

### 4.1 构造与生命周期

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 1 | `modi_bus_canevo()` | 无 | — | 构造函数 |
| 2 | `~modi_bus_canevo()` | 无 | — | 析构函数 |

> 禁止拷贝构造和拷贝赋值。

### 4.2 总线控制

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 4 | `Close()` | 无 | `void` | 关闭总线，自动停止控制循环线程和 Rx 线程，释放所有资源 |
| 5 | `IsOpen()` | 无 | `bool` — true: 已打开 | 查询总线是否已打开 |
| 6 | `NrtScanJoints()` | 无 | `std::vector<uint8_t>` — 在线节点 CAN ID 列表 | 当前实现逐个读取候选节点的 0x00/0x0C，只要节点响应就加入结果，因此可能同时返回关节和工具 IO 节点；按 ID 从小到大排列 [非实时接口] |

### 4.3 实时控制循环

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 7 | `RtStepOnce()` | 无 | `int` — CanEvoError::kOk 成功 | 发送一次 SYNC。用户需要在自己的实时线程中按 `sync_period_us` 周期调用；SDK 不创建用户控制循环线程 [实时接口] |

> **典型用法**：
> ```cpp
> TaskConfig config;
> config.sync_period_us = 5000;  // 5ms 周期
> config.cpu_affinity = 2;  // 绑定到 CPU 2
> 
> bus.Open("can0", config);
> // 用户自己的实时线程：
> while (running) {
>     bus.RtStepOnce();
>     joint.RtSetCspTargetPosition(target_pos);
>     // 按 config.sync_period_us 进行绝对时间调度
> }
> ```

### 4.4 超时配置

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 9 | `SetSdoTimeoutMs(ms)` | `ms`: 超时毫秒数（const int） | `void` | 设置 SDO 默认超时（作为后续创建 joint 的默认值） |
| 10 | `SetPdoTimeoutMs(ms)` | `ms`: 超时毫秒数（const int） | `void` | 设置 PDO 默认超时 |

### 4.5 modi_node_canevo 公共节点接口

`modi_node_canevo` 是关节节点和工具 IO 节点共同继承的基类。它不能直接作为
具体设备使用，构造函数受保护；应用层应创建 `modi_joint_canevo` 或
`modi_tool_io_canevo`。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 1 | `~modi_node_canevo()` | 无 | — | 虚析构函数，释放节点资源并从总线注销 |
| 2 | `NrtDestroy()` | 无 | `void` | 释放当前节点绑定，从总线节点注册表中注销 [非实时接口] |
| 3 | `NrtGetProtocolVersion()` | 无 | `uint16_t` | 读取通用对象 `0x00/0x01` 的协议版本；失败返回默认值 |
| 4 | `NrtGetModuleType()` | 无 | `uint32_t` | 读取通用对象 `0x00/0x02` 的模块类型；可用于设备分类 |
| 5 | `NrtGetVendorCode()` | 无 | `uint32_t` | 读取通用对象 `0x00/0x03` 的厂商代号；失败返回默认值 |
| 6 | `NrtGetLastSdoAbortCode()` | 无 | `uint16_t` | 返回最近一次 SDO Abort 码；只读缓存，不会发起新的 SDO 请求 |

以下接口是派生类内部使用的 `protected` 公共能力，不建议应用层直接依赖：

| 接口名字 | 参数 | 返回值 | 说明 |
|---------|------|--------|------|
| `NrtAttachNode(bus, node_id)` | 已打开的 `modi_bus_canevo&`、节点 ID | `int` | 检查参数、绑定底层节点并注册到总线 |
| `NrtReadU16(index, sub, value)` | 对象主索引、子索引、输出值 | `int` | 读取一个 `uint16_t` SDO 对象 |
| `NrtWriteU16(index, sub, value)` | 对象主索引、子索引、写入值 | `int` | 写入一个 `uint16_t` SDO 对象 |

### 4.6 modi_tool_io_canevo 工具 IO 接口

`modi_tool_io_canevo` 只表示工具 IO 板，不提供关节位置、速度、控制字和
PDO 接口。工具 IO 接口全部是 SDO 非实时接口，会等待从站响应。

通道编号统一采用 0-based：

| `index` | 原理图通道 |
|--------:|------------|
| 0 | 第 1 路：AI0、DI0、DO0 |
| 1 | 第 2 路：AI1、DI1、DO1 |

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 1 | `modi_tool_io_canevo()` | 无 | — | 构造工具 IO 节点对象 |
| 2 | `~modi_tool_io_canevo()` | 无 | — | 析构并释放节点资源 |
| 3 | `NrtInit(bus, node_id)` | 已打开的总线引用、工具 IO 节点 ID | `int` | 绑定工具 IO 节点；不会写入关节同步周期 |
| 4 | `RtGetToolSupplyVoltage(voltage_v)` | `float& voltage_v` 输出电压 | `int` | 读取 `0xE0/0x00`，原始值乘 `0.01` 得到 V |
| 5 | `RtGetToolAnalogInput(index, voltage_v)` | `const uint8_t index`、`float& voltage_v` | `int` | `index=0` 读 `0xE0/0x03`，`index=1` 读 `0xE0/0x04`，单位 V |
| 6 | `RtGetToolDigitalInput(index, value)` | `const uint8_t index`、`bool& value` | `int` | 读取 `0xE0/0x05`，返回指定 DI 通道状态 |
| 7 | `RtGetToolDigitalOutput(index, value)` | `const uint8_t index`、`bool& value` | `int` | 读取 `0xE0/0x06`，返回指定 DO 通道状态 |
| 8 | `RtSetToolDigitalOutput(index, value)` | `const uint8_t index`、`bool value` | `int` | 先读取当前 DO 位图，只修改指定通道，再写回 `0xE0/0x06` |

AI、DI、DO 接口传入 `index >= 2` 时返回 `CanEvoError::kInvalidParam`。
工具 IO 接口失败时，应结合返回值和 `NrtGetLastSdoAbortCode()` 判断是超时
还是从站拒绝。DO 设置会真实改变 24V 输出，测试时应确认外部负载和接线安全。

---

## 5. modi_joint_canevo 接口列表

代表总线上的一个关节节点（node_id 1~62），负责 PDO 实时控制和 SDO 配置诊断。

### 5.1 构造与生命周期

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 1 | `modi_joint_canevo()` | 无 | — | 构造函数 |
| 2 | `~modi_joint_canevo()` | 无 | — | 析构函数（自动调用 NrtDestroy） |
| 3 | `NrtInit(bus, node_id)` | `bus`: 已打开的总线实例引用（modi_bus_canevo&）<br>`node_id`: 节点 ID（const uint8_t，1~62） | `int` — CanEvoError::kOk 成功；kBusNotOpen 总线未打开；kInvalidParam 参数非法 | 初始化关节，绑定到总线和节点 ID。会自动从 `TaskConfig` 读取控制周期并通过 SDO（0x00/0x0F）同步到关节。若已初始化则先自动释放 [非实时接口] |
| 4 | `NrtDestroy()` | 无 | `void` | 释放关节资源，从总线注销 [非实时接口] |

> 禁止拷贝构造和拷贝赋值。

### 5.2 PDO 实时控制（非阻塞）

所有 `Set*Target*` 函数直接通过 `::write()` 系统调用发送 CAN-FD 帧，controlword 由 SDK 内部缓存自动携带。

典型调用顺序（在控制循环回调中）：① `joint.RtGetJointStatus(st)` → ② `joint.RtSetCspTargetPosition(pos_rad)`

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 6 | `RtSetCspTargetPosition(target_pos_rad)` | `target_pos_rad`: 目标位置（const float），单位：rad | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | CSP 模式：发送目标位置（RxPDO0，cob_id = 0x200 + node_id） [实时接口] |
| 7 | `RtSetCsvTargetVelocity(target_vel_rads)` | `target_vel_rads`: 目标速度（const float），单位：rad/s | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | CSV 模式：发送目标速度（RxPDO1，cob_id = 0x240 + node_id） [实时接口] |
| 8 | `RtSetCstTargetCurrent(target_cur_a)` | `target_cur_a`: 目标转矩电流（const float），单位：A | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | CST 模式：发送目标转矩电流（RxPDO2，cob_id = 0x280 + node_id） [实时接口] |
| 9 | `RtSetPpTargetPosition(target_pos_rad, profile_vel_rads, profile_acc_radss, profile_dec_radss)` | 目标位置、轮廓速度、轮廓加速度、轮廓减速度 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | PP 模式：发送目标位置和轮廓参数（RxPDO3，cob_id = 0x2C0 + node_id） [实时接口] |
| 10 | `RtSetPvTargetVelocity(target_vel_rads, profile_acc_radss, profile_dec_radss)` | 目标速度、轮廓加速度、轮廓减速度 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | PV 模式：发送目标速度和轮廓参数（RxPDO4，cob_id = 0x300 + node_id） [实时接口] |
| 11 | `RtSetMitTarget(target_pos_rad, target_vel_rads, target_torque_nm, kp, kd)` | 目标位置、目标速度、前馈力矩、刚度、阻尼 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | MIT 模式：发送混合控制参数（RxPDO6，cob_id = 0x380 + node_id） [实时接口] |

### 5.3 状态读取（非阻塞）

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 13 | `RtGetJointStatus(out)` | `out`: [out] 输出状态结构体（JointStatus&） | `int` — kOk 成功；kNotInitialized 未初始化；kPdoTimeout 无有效反馈、过期或快照正在更新 | 接收线程解析 TxPDO0/TxPDO1，Get 只复制已解析状态；重复读取不要求新帧，失败不修改 out [实时接口] |
| 14 | `RtGetEmcy(out_fault)` | `out_fault`: [out] 输出故障码枚举（CanEvoFault&） | `bool` — true: 已收到过 EMCY 状态；false: 尚未收到 | 非消费式读取最新 EMCY 状态缓存，可周期调用。收到 0x0000 或清故障成功后返回 kNone（cob_id = 0x80 + node_id） [实时接口] |

### 5.4 控制字控制（非阻塞）

修改内部 controlword 缓存，下次 PDO 帧发送时自动生效。所有函数均为非阻塞操作。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 16 | `RtEstop()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | 触发急停（设置控制字 bit2 = 1） [实时接口] |
| 17 | `RtClearEstop()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | 清除急停（设置控制字 bit2 = 0） [实时接口] |

### 5.5 状态查询辅助（非阻塞，从PDO缓存读取）

内部从已解析的工程量快照读取状态字位，无需传入状态字参数，不再解码 PDO 或换算单位。
PDO 有效期取初始化时的总线配置，默认 50 ms；反馈不可用时，伺服状态返回 kInit，
模式返回原有缺省值 kCsp。需要识别通信失败时，应检查 `RtGetJointStatus()` 的返回码。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 18 | `RtGetServoState()` | 无 | `CanEvoServoState` — 伺服状态机枚举值 | 获取伺服状态机状态（解析状态字 bit0~bit3） [实时接口] |
| 19 | `RtGetCurrentMode()` | 无 | `CanEvoMode` — 当前工作模式枚举值 | 获取当前工作模式（解析状态字 bit12~bit15） [实时接口] |

### 5.6 状态查询辅助（阻塞，通过SDO读取）

通过 SDO 读取状态字（0x21/0x01）并解析，阻塞调用。适用于初始化阶段或非实时诊断场景。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 22 | `NrtGetServoState()` | 无 | `CanEvoServoState` — 伺服状态机枚举值 | 通过 SDO 获取伺服状态机状态（读取 0x21/0x01，解析 bit0~bit3） [非实时接口] |
| 23 | `NrtGetCurrentMode()` | 无 | `CanEvoMode` — 当前工作模式枚举值 | 通过 SDO 获取当前工作模式（读取 0x21/0x01，解析 bit12~bit15） [非实时接口] |
| 24 | `NrtIsRunning()` | 无 | `bool` — true: 伺服使能运行中 | 通过 SDO 检查是否处于运行状态（读取 0x21/0x01，判断状态 = kRunning） [非实时接口] |

### 5.7 SDO 设备信息（阻塞，Index 0x00）

所有 get 接口直接返回结果值，SDO 通信失败时返回 0 / 默认值。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 25 | `NrtGetProtocolVersion()` | 无 | `uint16_t` — 协议版本 | 0x00/0x01 读取协议版本（R） [非实时接口] |
| 26 | `NrtGetModuleType()` | 无 | `uint32_t` — 关节代号 | 0x00/0x02 读取关节代号（R） [非实时接口] |
| 27 | `NrtGetVendorCode()` | 无 | `uint32_t` — 厂商代号 | 0x00/0x03 读取厂商代号（R） [非实时接口] |
| 28 | `NrtGetGlobalId(id)` | `id`: [out] 输出数组（uint32_t[4]） | `int` — CanEvoError::kOk 成功 | 0x00/0x04~0x07 读取关节全球 ID（4×uint32，R） [非实时接口] |
| 29 | `NrtGetFaultCode()` | 无 | `CanEvoFault` — 故障码枚举值，kNone 表示无故障 | 0x00/0x08 读取故障代码（SDO 阻塞轮询，R） [非实时接口] |
| 30 | `NrtGetWarnCode()` | 无 | `CanEvoWarn` — 警告码枚举值，kNone 表示无警告 | 0x00/0x09 读取警告代码（SDO 阻塞轮询，R） [非实时接口] |
| 31 | `NrtGetDiagInfo()` | 无 | `uint16_t` — 诊断信息 | 0x00/0x0A 读取诊断信息（R） [非实时接口] |
| 32 | `NrtGetCanBaud()` | 无 | `uint16_t` — 波特率编码 | 0x00/0x0B 读取 CAN 波特率编码（RW） [非实时接口] |
| 33 | `NrtSetCanBaud(baud)` | `baud`: 波特率编码（const uint16_t） | `int` — CanEvoError::kOk 成功 | 0x00/0x0B 写入 CAN 波特率编码 — 保存参数 + 重启后生效 [非实时接口] |
| 34 | `NrtGetCanId()` | 无 | `uint16_t` — CAN ID（1~62） | 0x00/0x0C 读取 CAN ID（RW） [非实时接口] |
| 35 | `NrtSetCanId(can_id)` | `can_id`: CAN ID（const uint16_t，1~62） | `int` — CanEvoError::kOk 成功 | 0x00/0x0C 写入 CAN ID — 保存参数 + 重启后生效 [非实时接口] |
| 36 | `NrtGetFwVersion()` | 无 | `uint16_t` — 固件版本 | 0x00/0x0D 读取固件版本（R） [非实时接口] |
| 37 | `NrtGetHwVersion()` | 无 | `uint16_t` — 硬件版本 | 0x00/0x0E 读取硬件版本（R） [非实时接口] |
| 38 | `NrtGetSyncPeriod()` | 无 | `uint16_t` — 同步周期，单位：us | 0x00/0x0F 读取同步周期（RW） [非实时接口] |
| 39 | `NrtGetCommTimeout()` | 无 | `uint16_t` — 通信超时时间，单位：ms | 0x00/0x10 读取通信超时时间（RW） [非实时接口] |
| 40 | `NrtSetCommTimeout(ms)` | `ms`: 超时时间（const uint16_t），单位：ms | `int` — CanEvoError::kOk 成功 | 0x00/0x10 写入通信超时时间 [非实时接口] |

### 5.8 SDO 关节参数（阻塞，Index 0x01）

位置、速度、加速度相关接口的公开单位为 rad / rad/s / rad/s²，SDK 内部自动完成与协议层 deg / rpm 的转换。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 41 | `NrtGetGearRatio(num, den)` | `num`: [out] 分子（uint16_t&）<br>`den`: [out] 分母（uint16_t&） | `int` — CanEvoError::kOk 成功 | 0x01/0x00~0x01 获取减速比（R），减速比 = num / den [非实时接口] |
| 42 | `NrtGetMaxSpeed()` | 无 | `float` — 最大速度，单位：rad/s | 0x01/0x02 获取最大速度（RW） [非实时接口] |
| 43 | `NrtSetMaxSpeed(rads)` | `rads`: 最大速度（const float），单位：rad/s | `int` — CanEvoError::kOk 成功 | 0x01/0x02 设置最大速度 [非实时接口] |
| 44 | `NrtGetMaxAccel()` | 无 | `float` — 最大加速度，单位：rad/s² | 0x01/0x03 获取最大加速度（RW） [非实时接口] |
| 45 | `NrtSetMaxAccel(radss)` | `radss`: 最大加速度（const float），单位：rad/s² | `int` — CanEvoError::kOk 成功 | 0x01/0x03 设置最大加速度 [非实时接口] |
| 46 | `NrtGetMaxDecel()` | 无 | `float` — 最大减速度，单位：rad/s² | 0x01/0x04 获取最大减速度（RW） [非实时接口] |
| 47 | `NrtSetMaxDecel(radss)` | `radss`: 最大减速度（const float），单位：rad/s² | `int` — CanEvoError::kOk 成功 | 0x01/0x04 设置最大减速度 [非实时接口] |
| 48 | `NrtGetEstopDecel()` | 无 | `float` — 急停减速度，单位：rad/s² | 0x01/0x05 获取急停减速度（RW） [非实时接口] |
| 49 | `NrtSetEstopDecel(radss)` | `radss`: 急停减速度（const float），单位：rad/s² | `int` — CanEvoError::kOk 成功 | 0x01/0x05 设置急停减速度 [非实时接口] |
| 50 | `NrtGetMaxPos()` | 无 | `float` — 最大位置，单位：rad | 0x01/0x06 获取最大位置（RW） [非实时接口] |
| 51 | `NrtSetMaxPos(rad)` | `rad`: 最大位置（const float），单位：rad | `int` — CanEvoError::kOk 成功 | 0x01/0x06 设置最大位置 [非实时接口] |
| 52 | `NrtGetMinPos()` | 无 | `float` — 最小位置，单位：rad | 0x01/0x07 获取最小位置（RW） [非实时接口] |
| 53 | `NrtSetMinPos(rad)` | `rad`: 最小位置（const float），单位：rad | `int` — CanEvoError::kOk 成功 | 0x01/0x07 设置最小位置 [非实时接口] |
| 54 | `NrtSetMechZero()` | 无 | `int` — CanEvoError::kOk 成功 | 0x01/0x08 设置机械零点（W，写入 0x0001 触发）。建议在伺服失能状态下执行 [非实时接口] |
| 55 | `NrtGetMechZeroOk()` | 无 | `uint16_t` — 1=成功 | 0x01/0x09 读取机械零点设置成功标志（R） [非实时接口] |
| 56 | `NrtSetPosLimitEnable(enable)` | `enable`: 使能标志（const uint16_t，1=使能/0=禁止） | `int` — CanEvoError::kOk 成功 | 0x01/0x0A 位置限制使能（W） [非实时接口] |
| 57 | `NrtGetPosLimitStatus()` | 无 | `uint16_t` — 0=未使能，1=已使能 | 0x01/0x0B 读取位置限制状态（R） [非实时接口] |
| 58 | `NrtSetBrakeControl(val)` | `val`: 抱闸控制字（const uint16_t）<br>kCanevoBrakeOpen(0xAA55)=打开<br>kCanevoBrakeClose(0xBB66)=关闭 | `int` — CanEvoError::kOk 成功 | 0x01/0x0C 抱闸控制（W） [非实时接口] |
| 59 | `NrtGetBrakeStatus()` | 无 | `uint16_t` — 0=关闭，1=打开 | 0x01/0x0D 读取抱闸状态（R） [非实时接口] |
| 60 | `NrtSaveParams()` | 无 | `int` — CanEvoError::kOk 成功 | 0x01/0xF0 保存参数（W，写入 0x0001 触发）。建议在伺服失能状态下执行 [非实时接口] |
| 61 | `NrtGetSaveParamsOk()` | 无 | `uint16_t` — 1=成功 | 0x01/0xF1 读取参数保存成功标志（R） [非实时接口] |

### 5.9 SDO 控制器参数（阻塞，Index 0x07）

全部为 uint16 类型，RW 权限。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 62 | `int NrtGetCtrlParam(const uint8_t& sub, uint16_t& value)` | `sub`: 输入子索引（0x00~0x0A）<br>`value`: 输出参数原始值，仅读取成功时写入 | `0` 表示成功，其他值为 CanEvo 错误码 | 0x07/sub 通用读取控制器参数 [非实时接口] |
| 63 | `NrtSetCtrlParam(sub, val)` | `sub`: 子索引（const uint8_t，0x00~0x0A）<br>`val`: 写入值（const uint16_t） | `int` — CanEvoError::kOk 成功 | 0x07/sub 通用写入控制器参数 [非实时接口] |

### 5.10 SDO 编码器及摩擦参数、力矩系数（阻塞，Index 0x08 / 0x1F）

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 64 | `NrtGetMotorEncRes()` | 无 | `uint32_t` — 分辨率，单位：Pulse/Rev | 0x08/0x00 读取电机轴编码器分辨率（R） [非实时接口] |
| 65 | `NrtGetOutputEncRes()` | 无 | `uint32_t` — 分辨率，单位：Pulse/Rev | 0x08/0x01 读取输出轴编码器分辨率（R） [非实时接口] |

摩擦参数通过 `index` 逐项访问，`index` 取值 `0~6`，对应子索引 `0x08/0x08~0x0E`。协议数据为 `uint16_t`：读取时除以 `1000.0f`；设置时乘以 `1000.0f`，四舍五入到最近整数后写入，分辨率为 `0.001`。

| 接口名字 | 参数 | 返回值 | 说明 |
|---------|------|--------|------|
| `NrtGetFrictionParam(index)` | `index`: const uint8_t，参数编号 0~6 | `float` — 原始值 / 1000；index 越界或 SDO 读取失败返回 `0.0f` | 读取 0x08/(0x08+index) [非实时接口] |
| `NrtSetFrictionParam(index, value)` | `index`: const uint8_t，0~6<br>`value`: const float，0.0f~65.535f | `int` — 成功 kOk；index 越界、NaN、无穷值或超范围返回 kInvalidParam；其他错误透传 SDO 返回码 | 写入 0x08/(0x08+index)，协议数据为 uint16_t [非实时接口] |
| `NrtGetTorqueCoefficient()` | 无 | `float` — 力矩系数，单位：N·m/A | 0x1F/0x03，读取协议 float 原值，无缩放；SDO 失败返回 0.0f [非实时接口] |

```cpp
// joint 为已初始化的 modi_joint_canevo 实例。
// index 0~6 对应子索引 0x08~0x0E。
const int ret = joint.NrtSetFrictionParam(0, 1.234f);  // 写入原始值 1234
if (ret != static_cast<int>(CanEvoError::kOk)) {
  // 处理参数错误或 SDO 通信错误。
}
const float friction0 = joint.NrtGetFrictionParam(0);  // 原始值 1234 → 1.234f
const float torque_coefficient = joint.NrtGetTorqueCoefficient();  // N·m/A
```

单关节完整读-写-保存-读校验示例：

```bash
example_single_joint_friction_param_roundtrip can0 1 1.234 0.100 0.200 0.300 0.400 0.000 0.000
```

参数依次对应 CAN 接口、关节 Node ID 和 p0~p6。程序先打印原值，再按命令行参数
写入全部七项，随后触发 flash 保存（0x01/0xF0）并轮询保存成功标志（0x01/0xF1，
最多等 3s），最后回读验证。它会覆盖目标关节的摩擦参数且**掉电保持**；请确认
CAN 接口及 Node ID，并先备份原参数。固件以 0.001 为步进量化，校验按量化后的值比较。

`NrtGetFrictionParam` 失败时返回 `0.0f`，与合法零值无法仅凭返回值区分（与 `NrtGetTorqueCoefficient` 一致）；需要判定读取失败时请调用方自行比对多次结果或改用 SDO 原始接口。每个关节实例独立访问其绑定的节点；多个关节分别调用即可。逐项调用时每次接口调用对应一次 SDO 操作，不保证设备端原子写入。

### 5.11 SDO PP 模式轮廓参数（阻塞，Index 0x21）

一次性设置 PP 模式的所有轮廓参数，通过 SDO 依次写入 0x21/0x07, 0x21/0x08, 0x21/0x09, 0x21/0x02。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 66 | `NrtSetPpTargetPosition(target_pos, vel, acc)` | `target_pos`: 目标位置（const float），单位：rad<br>`vel`: 轮廓速度（const float），单位：rad/s<br>`acc`: 轮廓加速度/减速度（const float），单位：rad/s² | `int` — CanEvoError::kOk 成功 | 一次性设置 PP 模式轮廓参数，写入顺序为轮廓速度、轮廓加速度、轮廓减速度、目标位置 [非实时接口] |
| 67 | `NrtSetPvTargetVelocity(target_vel_rads, acc_radss)` | 目标速度、轮廓加速度/减速度 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | PV 模式：通过 SDO 写入 0x21/0x08、0x21/0x09、0x21/0x03，目标速度最后写入 [非实时接口] |
| 68 | `NrtSetPtTargetCurrent(target_cur_a, current_slope_as)` | 目标转矩电流、电流斜率 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | PT 模式：通过 SDO 写入 0x21/0x04、0x21/0x06 [非实时接口] |

### 5.12 SDO 关节实际状态（阻塞，Index 0x20，只读）

读取关节的实际运行状态量，所有接口均为只读，用于诊断和标定。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 67 | `NrtGetActualPosition()` | 无 | `float` — 实际位置，单位：rad | 0x20/0x00 读取实际位置（R） [非实时接口] |
| 68 | `NrtGetActualVelocity()` | 无 | `float` — 实际速度，单位：rad/s | 0x20/0x01 读取实际速度（R） [非实时接口] |
| 69 | `NrtGetActualCurrent()` | 无 | `float` — 实际转矩电流，单位：A | 0x20/0x02 读取实际转矩电流（R） [非实时接口] |
| 70 | `NrtGetActualAcceleration()` | 无 | `float` — 实际加速度，单位：rad/s² | 0x20/0x03 读取实际加速度（R） [非实时接口] |
| 71 | `NrtGetActualTorque()` | 无 | `float` — 实际转矩，单位：Nm | 0x20/0x04 读取实际转矩（R） [非实时接口] |
| 72 | `NrtGetPositionTrackingError()` | 无 | `float` — 位置跟踪误差，单位：rad | 0x20/0x05 读取位置跟踪误差（R） [非实时接口] |
| 73 | `NrtGetBusVoltage()` | 无 | `float` — 母线电压，单位：V | 0x20/0x06 读取母线电压（R，raw×0.01→V） [非实时接口] |
| 74 | `NrtGetPcbTemperature()` | 无 | `float` — PCB 温度，单位：℃ | 0x20/0x07 读取 PCB 温度（R，raw×0.1→℃） [非实时接口] |
| 75 | `NrtGetMotorTemperature()` | 无 | `float` — 电机温度，单位：℃ | 0x20/0x08 读取电机温度（R，raw×0.1→℃） [非实时接口] |
| 76 | `NrtGetGearboxTemperature()` | 无 | `float` — 减速器温度，单位：℃ | 0x20/0x09 读取减速器温度（R，raw×0.1→℃） [非实时接口] |
| 77 | `NrtGetElectricalAngle()` | 无 | `float` — 电角度，单位：rad | 0x20/0x0A 读取电角度（R，raw×0.1 deg→rad） [非实时接口] |

### 5.13 SDO 控制字操作（阻塞）

通过 SDO 直接读写控制字（0x21/0x00），每次只修改相应位，不改变其他位。操作完成后控制字立即生效，无需等待 PDO 发送。所有函数均为阻塞调用，会等待从站应答或超时。

| 序号 | 接口名字 | 参数 | 返回值 | 说明 |
|------|---------|------|--------|------|
| 78 | `NrtEnable(mode)` | `mode`: 目标模式（const CanEvoMode） | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | SDO 方式伺服使能并设置工作模式（设置控制字 bit1 = 1 和 bit12~bit15）。通过 SDO 修改控制字，操作完成后控制字立即生效，无需等待 PDO 发送 [非实时接口] |
| 79 | `NrtDisable()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | SDO 方式伺服失能，仅清除控制字 bit1，不修改 bit12~bit15 模式位，操作完成后控制字立即生效，无需等待 PDO 发送 [非实时接口] |
| 80 | `NrtClearFault()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | SDO 方式清除故障（触发控制字 bit0 单周期脉冲）。通过 SDO 发送单周期脉冲(bit0=1然后自动清0)，仅在故障状态时有效 [非实时接口] |
| 81 | `NrtEstop()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | SDO 方式触发急停（设置控制字 bit2 = 1）。通过 SDO 修改控制字 bit2=1，每次只修改急停位，不改变其他位 [非实时接口] |
| 82 | `NrtClearEstop()` | 无 | `int` — CanEvoError::kOk 成功；kNotInitialized 未初始化 | SDO 方式清除急停（设置控制字 bit2 = 0）。通过 SDO 修改控制字 bit2=0，每次只修改急停位，不改变其他位 [非实时接口] |

> **与 Rt 接口的区别**：
> - **Rt 接口**（如 `RtEstop()` / `RtClearEstop()`）：修改内部 controlword 缓存（非阻塞），下次 PDO 帧发送时自动携带生效，适用于实时控制循环
> - **Nrt 接口**（如 `NrtEnable(mode)`）：通过 SDO 直接读写控制字（阻塞），操作完成后立即生效，适用于初始化/配置阶段或需要立即生效的场景

---

## 6. PDO 映射方案

### 6.1 RxPDO（主站 → 从站，控制指令）

| PDO | cob_id | 数据内容 | 长度 |
|-----|--------|---------|------|
| RxPDO0 | 0x200 + node_id | controlword(u16) + 目标位置(float, deg) | 8B |
| RxPDO1 | 0x240 + node_id | controlword(u16) + 目标速度(float, rpm) | 8B |
| RxPDO2 | 0x280 + node_id | controlword(u16) + 目标电流(float, A) | 8B |
| RxPDO3 | 0x2C0 + node_id | controlword(u16) + 目标位置(float) + 轮廓速度(float) + 轮廓加速(float) + 轮廓减速(float) | 20B |
| RxPDO4 | 0x300 + node_id | controlword(u16) + 目标速度(float) + 轮廓加速(float) + 轮廓减速(float) | 16B |

### 6.2 TxPDO（从站 → 主站，状态反馈）

| PDO | cob_id | 数据内容 | 长度 |
|-----|--------|---------|------|
| TxPDO0 | 0x400 + node_id | statusword(u16) + 位置(float) + 速度(float) + 电流(float) + 加速度(float) + 母线电压(u16) + PCB温度(i16) + 电机温度(i16) | 24B |

### 6.3 其他

| 帧类型 | cob_id | 说明 |
|--------|--------|------|
| SYNC | 0x03F | 同步广播帧，由 Bus 发送 |
| EMCY | 0x080 + node_id | 紧急报文（故障时从站主动上报） |
| SDO Request | 0x780 + node_id | SDO 请求帧（主站 → 从站） |
| SDO Response | 0x7C0 + node_id | SDO 应答帧（从站 → 主站） |

---

## 7. 对象字典索引参考

| 对象索引 | 子索引 | 名称 | 类型 | 访问 | 接口 |
|---------|--------|------|------|------|------|
| 0x00 | 0x01 | 协议版本 | uint16 | R | `NrtGetProtocolVersion()` |
| 0x00 | 0x02 | 关节代号 | uint32 | R | `NrtGetModuleType()` |
| 0x00 | 0x03 | 厂商代号 | uint32 | R | `NrtGetVendorCode()` |
| 0x00 | 0x04~0x07 | 全球ID | uint32×4 | R | `NrtGetGlobalId()` |
| 0x00 | 0x08 | 故障代码 | uint16 | R | `NrtGetFaultCode()` |
| 0x00 | 0x09 | 警告代码 | uint16 | R | `NrtGetWarnCode()` |
| 0x00 | 0x0A | 诊断信息 | uint16 | R | `NrtGetDiagInfo()` |
| 0x00 | 0x0B | CAN波特率 | uint16 | RW | `NrtGetCanBaud()` / `NrtSetCanBaud()` |
| 0x00 | 0x0C | CAN ID | uint16 | RW | `NrtGetCanId()` / `NrtSetCanId()` |
| 0x00 | 0x0D | 固件版本 | uint16 | R | `NrtGetFwVersion()` |
| 0x00 | 0x0E | 硬件版本 | uint16 | R | `NrtGetHwVersion()` |
| 0x00 | 0x0F | 同步周期 | uint16 | RW | `NrtGetSyncPeriod()` / `NrtSetSyncPeriod()` |
| 0x00 | 0x10 | 通信超时 | uint16 | RW | `NrtGetCommTimeout()` / `NrtSetCommTimeout()` |
| 0x01 | 0x00~0x01 | 减速比 | uint16×2 | R | `NrtGetGearRatio()` |
| 0x01 | 0x02 | 最大速度 | float | RW | `NrtGetMaxSpeed()` / `NrtSetMaxSpeed()` |
| 0x01 | 0x03 | 最大加速度 | float | RW | `NrtGetMaxAccel()` / `NrtSetMaxAccel()` |
| 0x01 | 0x04 | 最大减速度 | float | RW | `NrtGetMaxDecel()` / `NrtSetMaxDecel()` |
| 0x01 | 0x05 | 急停减速度 | float | RW | `NrtGetEstopDecel()` / `NrtSetEstopDecel()` |
| 0x01 | 0x06 | 最大位置 | float | RW | `NrtGetMaxPos()` / `NrtSetMaxPos()` |
| 0x01 | 0x07 | 最小位置 | float | RW | `NrtGetMinPos()` / `NrtSetMinPos()` |
| 0x01 | 0x08 | 设置机械零点 | uint16 | W | `NrtSetMechZero()` |
| 0x01 | 0x09 | 机械零点标志 | uint16 | R | `NrtGetMechZeroOk()` |
| 0x01 | 0x0A | 位置限制使能 | uint16 | W | `NrtSetPosLimitEnable()` |
| 0x01 | 0x0B | 位置限制状态 | uint16 | R | `NrtGetPosLimitStatus()` |
| 0x01 | 0x0C | 抱闸控制 | uint16 | W | `NrtSetBrakeControl()` |
| 0x01 | 0x0D | 抱闸状态 | uint16 | R | `NrtGetBrakeStatus()` |
| 0x01 | 0xF0 | 保存参数 | uint16 | W | `NrtSaveParams()` |
| 0x01 | 0xF1 | 保存参数标志 | uint16 | R | `NrtGetSaveParamsOk()` |
| 0x07 | 0x00~0x0A | 控制器参数 | uint16 | RW | `NrtGetCtrlParam(sub, value)` / `NrtSetCtrlParam(sub, val)` |
| 0x08 | 0x00 | 电机轴编码器分辨率 | uint32 | R | `NrtGetMotorEncRes()` |
| 0x08 | 0x01 | 输出轴编码器分辨率 | uint32 | R | `NrtGetOutputEncRes()` |
| 0x08 | 0x08~0x0E | 关节摩擦参数 0~6 | uint16（原始值 / 1000） | RW | `NrtGetFrictionParam(index)` / `NrtSetFrictionParam(index, value)` |
| 0x1F | 0x03 | [MIT模式]力矩系数 | float，N·m/A | RW（SDK 提供读取） | `NrtGetTorqueCoefficient()` |
| 0x20 | 0x00 | 实际位置 | float | R | `NrtGetActualPosition()` |
| 0x20 | 0x01 | 实际速度 | float | R | `NrtGetActualVelocity()` |
| 0x20 | 0x02 | 实际转矩电流 | float | R | `NrtGetActualCurrent()` |
| 0x20 | 0x03 | 实际加速度 | float | R | `NrtGetActualAcceleration()` |
| 0x20 | 0x04 | 实际转矩 | float | R | `NrtGetActualTorque()` |
| 0x20 | 0x05 | 位置跟踪误差 | float | R | `NrtGetPositionTrackingError()` |
| 0x20 | 0x06 | 母线电压 | uint16 | R | `NrtGetBusVoltage()` |
| 0x20 | 0x07 | PCB温度 | int16 | R | `NrtGetPcbTemperature()` |
| 0x20 | 0x08 | 电机温度 | int16 | R | `NrtGetMotorTemperature()` |
| 0x20 | 0x09 | 减速器温度 | int16 | R | `NrtGetGearboxTemperature()` |
| 0x20 | 0x0A | 电角度 | uint16 | R | `NrtGetElectricalAngle()` |
| 0x21 | 0x00 | 控制字 | uint16 | RW | `NrtEnable(mode)` / `NrtDisable()` / `NrtClearFault()` / `NrtEstop()` / `NrtClearEstop()`（SDO方式，阻塞）<br>实时路径可通过 `RtEstop()` / `RtClearEstop()` 修改相应控制位 |
| 0x21 | 0x02 | PP模式目标位置 | float | RW | `NrtSetPpTargetPosition()`（一次性设置所有PP参数） |
| 0x21 | 0x07 | 轮廓速度 | float | RW | `NrtSetPpTargetPosition()`（一次性设置所有PP参数） |
| 0x21 | 0x08 | 轮廓加速度 | float | RW | `NrtSetPpTargetPosition()`（一次性设置所有PP参数） |
| 0x21 | 0x09 | 轮廓减速度 | float | RW | `NrtSetPpTargetPosition()`（一次性设置所有PP参数） |

---

## 8. 典型用法

```cpp
#include <csignal>
#include "modi_joint_canevo.h"

// 全局指针用于信号处理
static modi_bus_canevo* g_bus = nullptr;
static modi_joint_canevo* g_joint = nullptr;

// 信号处理函数（Ctrl+C 优雅退出）
void SignalHandler(int signum) {
    std::cout << "\n收到中断信号，正在清理资源..." << std::endl;
    
    if (g_joint) {
        g_joint->NrtDisable();  // 失能关节
        g_joint->NrtDestroy();  // 释放关节资源
    }
    
    if (g_bus) {
        g_bus->Close();  // 关闭总线（自动停止控制循环和 Rx 线程）
        std::cout << "资源已释放" << std::endl;
    }
    
    std::exit(signum);
}

int main() {
    // 1. 配置任务参数
    TaskConfig config;
    config.sync_period_us = 5000;    // 5ms 控制周期
    config.cpu_affinity = 2;    // 绑定到 CPU 2（隔离核心）

    // 2. 创建总线和关节对象
    modi_bus_canevo bus;
    modi_joint_canevo joint;
    
    g_bus = &bus;
    g_joint = &joint;
    
    // 注册信号处理函数
    std::signal(SIGINT, SignalHandler);   // Ctrl+C
    std::signal(SIGTERM, SignalHandler);  // kill 命令

    // 3. 打开总线（配置实时参数）
    if (bus.Open("can0", config) != static_cast<int>(CanEvoError::kOk)) {
        std::cerr << "✗ 无法打开 CAN 总线" << std::endl;
        return -1;
    }

    // 4. 初始化关节（会自动同步控制周期到关节）
    if (joint.NrtInit(bus, 1) != static_cast<int>(CanEvoError::kOk)) {
        std::cerr << "✗ 关节初始化失败" << std::endl;
        bus.Close();
        return -1;
    }

    // 5. 设置机械零点（可选）
    joint.NrtDisable();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    joint.NrtSetMechZero();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 6. 使能关节
    if (joint.NrtEnable(CanEvoMode::kCsp) != static_cast<int>(CanEvoError::kOk)) {
        std::cerr << "✗ 关节使能失败" << std::endl;
        bus.Close();
        return -1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 7. 用户自己创建实时控制循环
    float target_pos_rad = 0.0f;
    while (running) {
        // 每个控制周期执行一次（5ms）
        bus.RtStepOnce();  // 发送 SYNC

        target_pos_rad += 1.0f * (M_PI / 180.0f);  // 每次步进 1 度
        joint.RtSetCspTargetPosition(target_pos_rad);

        // 可选：读取关节状态
        // JointStatus st;
        // joint.RtGetJointStatus(st);
        // 按 config.sync_period_us 进行绝对时间调度
    }

    std::cout << "控制循环运行中，按 Ctrl+C 终止..." << std::endl;

    return 0;
}
```
---

## 9. 注意事项

1. **实时接口（Rt 前缀）**：所有以 `Rt` 开头的接口为实时接口，包括 PDO 控制、状态读取、控制字控制等。PDO 通过实时专用 socket 发送，不经过 SDO 发送互斥锁。典型接口：`RtSetCspTargetPosition()`、`RtGetJointStatus()` 等。

2. **非实时接口（Nrt 前缀）**：所有以 `Nrt` 开头的接口为非实时接口，包括生命周期管理、SDO 配置等。SDO 接口为同步阻塞调用，会等待从站应答或超时（默认 100ms），不应在实时控制循环中调用。典型接口：`NrtInit()`、`NrtDestroy()`、`NrtGetProtocolVersion()`、`NrtSetMaxSpeed()` 等。

3. **控制字管理**：`NrtEnable(mode)`、`NrtDisable()`、`NrtClearFault()` 通过 SDO 立即生效；`RtEstop()`、`RtClearEstop()` 修改内部 controlword 缓存（非阻塞），下次 PDO 帧发送时自动携带生效。

4. **SYNC 广播**：控制线程内部每个周期自动发送一次 SYNC，counter 0~255 循环递增。SYNC 使用独立 socket fd 发送，避免与 PDO 争抢锁。

5. **故障检测**：有两种方式获取故障信息：
   - `RtGetEmcy()`：非阻塞、非消费式读取最新 EMCY 缓存，适用于实时循环中的周期状态查询
   - `NrtGetFaultCode()`：SDO 阻塞轮询，适用于非实时的诊断查询

6. **单位转换**：所有面向用户的位置/速度/加速度接口均使用 rad 系单位，SDK 内部自动完成与协议层 deg / rpm 的转换。

7. **线程安全**：实时接口（Rt 前缀）建议在单线程实时循环中调用（减少周期抖动）；非实时接口（Nrt 前缀）同一 Joint 不建议并发（SDK 内部 per-joint 串行化）。

8. **生命周期**：必须先 `bus.Open()` → `joint.NrtInit()` → 使用 → `joint.NrtDestroy()` → `bus.Close()`。析构函数会自动调用 `NrtDestroy()`。
