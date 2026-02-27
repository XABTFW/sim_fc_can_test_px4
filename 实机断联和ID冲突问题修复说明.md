# 实机断联和系统ID冲突问题修复说明

## 问题描述

### 症状
1. **飞行一段时间后主机与地面站断开连接**
2. **重新连接后，主机的ID变成和从机一样的号码**
3. **操作无效，无法控制飞机**

### 影响范围
- 仅影响实机测试
- 仿真环境正常

## 根本原因分析

### 1. 数传带宽拥塞（主要原因）

**问题代码**（`mavlink_main.cpp` 第1417行）：
```cpp
const float unlimited_rate = -1.0f;
configure_stream_local("UAV_INFO", unlimited_rate);  // 无限制频率！
```

**后果**：
- `unlimited_rate = -1.0f` 表示消息尽可能快地发送
- UAV_INFO消息会以**最大速率**持续发送（可能达到50-100Hz）
- 主机发送2条UAV_INFO（目标位置+真实位置），实际频率翻倍
- 数传带宽（通常57600或115200波特率）被完全占满
- 心跳消息（HEARTBEAT）被延迟或丢失
- 地面站认为主机断联

### 2. 系统ID识别错误（次要原因）

**发生过程**：
1. 主机心跳消息因带宽拥塞而丢失
2. 地面站超时（默认5秒），认为主机断联
3. 从机的消息仍然正常到达（频率较低）
4. 地面站重新连接时，优先识别到从机的系统ID
5. 主机被错误地识别为从机的ID

### 3. 为什么仿真没问题？

- **仿真**：使用UDP/TCP通信，带宽几乎无限制
- **实机**：使用数传电台，带宽有限（57600-115200 bps）

## 修复方案

### 修改文件：`PX4_Swarm/src/modules/mavlink/mavlink_main.cpp`

**修改位置**：第1416-1421行

**修改前**：
```cpp
const float unlimited_rate = -1.0f;

configure_stream_local("UAV_INFO",unlimited_rate);
configure_stream_local("LEADER_ID",unlimited_rate);
configure_stream_local("SWARM_OPERATION_ACK", unlimited_rate);
configure_stream_local("S
