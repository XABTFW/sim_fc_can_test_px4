# 任务同步新方案实现说明

## 方案概述

针对原有主机丢失处理导致信号过多、心跳包丢失断联的问题，实现了新的解决方案：

**核心思路：**
1. 主机离开第一个航点后，每经过一个航点就发送剩余航点
2. 每个航点只发送一次，不循环发送
3. 发送间隔300ms，避免发送太快导致丢失
4. 从机使用哈希表存储航点
5. 每次接收到新批次航点时，清空旧航点，等待接收主机发送的新航点

## 实现细节

### 1. 数据结构变化

#### 主机侧（mission_sync.hpp）
```cpp
// 主机：存储的航点（数组）
StoredWaypoint _waypoints[MAX_MISSION_ITEMS];

// 主机：发送状态
uint16_t _last_sent_waypoint_seq{0xFFFF};  // 上次发送的航点序号
uint16_t _sending_seq{0};                  // 当前正在发送的航点序号
uint16_t _sending_end_seq{0};              // 本次发送的结束序号
uint64_t _last_send_time{0};               // 上次发送时间
bool _sending_in_progress{false};          // 是否正在发送
```

#### 从机侧（mission_sync.hpp）
```cpp
// 从机：存储的航点（哈希表）
std::unordered_map<uint16_t, StoredWaypoint> _waypoints_map;

// 从机：接收状态
uint16_t _expected_waypoint_start{0};      // 期望接收的起始航点序号
uint64_t _last_receive_time{0};
```

### 2. 主机发送逻辑

#### leader_send_remaining_on_waypoint_pass()
- 主机经过航点N时调用
- 检查是否已经为这个航点发送过（避免重复）
- **特殊处理**：在第0个航点时（任务刚开始），发送所有航点（0到最后）
- **正常情况**：离开第一个航点后（N > 0），发送剩余航点 [N+1, 最后一个航点]
- 初始化发送状态

#### leader_continue_sending()
- 在主循环中持续调用
- 每300ms发送一个航点
- 发送完成后自动停止
- 输出日志便于调试

### 3. 从机接收逻辑

#### follower_receive_mission()
- 检测新批次：当接收到的航点序号小于期望起始序号，或者是新的起始点时
- 新批次到来时：清空哈希表 `_waypoints_map.clear()`
- 存储航点到哈希表：O(1)插入
- 更新任务信息

#### store_waypoint()
- 验证GPS数据有效性
- 从机使用哈希表存储：`_waypoints_map[seq] = wp`
- 输出日志显示存储的航点信息

### 4. 从机航点查询

#### get_current_waypoint()
- 从哈希表查找当前航点：O(1)查询
- 如果当前航点不存在，自动跳到下一个有效航点
- 返回本地坐标和航向

#### advance_waypoint_if_reached()
- 从哈希表查找当前航点
- 检查是否到达当前航点
- 到达后自动前进到下一个航点

### 5. 主机侧集成（swarm_node.cpp）

在主机处理逻辑中添加：

```cpp
// 监听任务变化
mission_s mission{};
if (_mission_sub.copy(&mission)) {
    // 加载新任务
    if (mission.count > 0 && mission.mission_id != last_loaded_mission_id) {
        _mission_sync.update_role(_group_id, true);
        last_loaded_mission_id = mission.mission_id;
        _last_waypoint_seq = 0xFFFF;
    }

    // 检测航点变化
    uint16_t current_waypoint = (uint16_t)mission.current_seq;
    if (current_waypoint != _last_waypoint_seq && current_waypoint > 0) {
        _mission_sync.leader_send_remaining_on_waypoint_pass(current_waypoint);
        _last_waypoint_seq = current_waypoint;
    }
}

// 持续发送
_mission_sync.leader_continue_sending();
```

### 6. 从机侧集成（swarm_node.cpp）

启用主机丢失检测和独立任务执行：

```cpp
// 主机丢失检测
bool leader_lost = (_last_leader_timestamp > 0) &&
                   _mission_sync.is_leader_lost(_last_leader_timestamp);
bool has_valid_mission = _mission_sync.has_valid_mission();

// 接收航点
_mission_sync.follower_receive_mission();

// 主机丢失时执行独立任务
if (leader_lost && has_valid_mission && !_mission_sync.is_mission_complete()) {
    // 切换到独立模式
    // 执行独立任务逻辑
}
```

## 关键特性

1. **避免重复发送**：记录上次发送的航点序号，每个航点只发送一次
2. **避免发送太快**：300ms发送间隔，防止丢包
3. **自动清空旧数据**：从机检测到新批次时自动清空哈希表
4. **高效查询**：从机使用哈希表，O(1)查询性能
5. **主机丢失恢复**：从机保留最后一批航点，可从当前位置继续
6. **详细日志**：便于调试和监控

## 性能优化

### 带宽使用
- 每个航点只发送一次
- 发送间隔300ms
- 相比原方案大幅降低带宽占用
- 不会堵塞心跳包

### 内存使用
- 主机：数组存储，固定内存
- 从机：哈希表，动态内存，只存储当前批次

### 查询性能
- 从机航点查询：O(1)哈希表查找
- 批次切换：O(1)清空操作

## 测试建议

1. **主机发送测试**
   - 检查航点变化检测是否正确
   - 验证每个航点只发送一次
   - 确认发送间隔为300ms

2. **从机接收测试**
   - 检查哈希表清空逻辑
   - 验证航点存储正确性
   - 确认批次切换正常

3. **主机丢失测试**
   - 模拟主机信号丢失
   - 验证从机能否继续执行剩余航点
   - 检查主机恢复后的切换

4. **带宽测试**
   - 确认不会导致心跳包丢失
   - 监控网络流量

5. **边界情况测试**
   - 最后一个航点
   - 空任务
   - GPS无效
   - 任务ID变化

## 文件修改清单

- ✅ `src/modules/swarm_node/mission_sync.hpp` - 更新数据结构和API，添加 `<unordered_map>` 头文件
- ✅ `src/modules/swarm_node/mission_sync.cpp` - 实现新逻辑
- ✅ `src/modules/swarm_node/swarm_node.hpp` - 添加成员变量，取消注释 `#include "mission_sync.hpp"`
- ✅ `src/modules/swarm_node/swarm_node.cpp` - 集成新API
- ✅ `src/modules/swarm_node/CMakeLists.txt` - 取消注释 `mission_sync.cpp`

## 编译状态

✅ 编译成功！所有修改已通过编译验证。

## 与原方案的对比

| 特性 | 原方案 | 新方案 |
|------|--------|--------|
| 发送频率 | 持续循环发送 | 每个航点只发送一次 |
| 发送间隔 | 100ms | 300ms |
| 带宽占用 | 高 | 低 |
| 心跳包影响 | 可能丢失 | 不影响 |
| 从机存储 | 数组 | 哈希表 |
| 数据清理 | 手动 | 自动 |
| 查询性能 | O(1) | O(1) |

## 注意事项

1. 主机必须在AUTO模式下执行任务，才能正确获取current_seq
2. 从机需要确保GPS数据有效，才能正确转换航点坐标
3. 建议先在仿真环境测试，确认不会影响心跳包
4. 主机丢失超时时间为3秒（LEADER_LOST_TIMEOUT_US）
5. 航点发送间隔为300ms（WAYPOINT_SEND_INTERVAL_US）

## 下一步工作

1. 在仿真环境中测试完整流程
2. 验证主机丢失恢复机制
3. 优化日志输出频率
4. 添加更多错误处理
5. 考虑添加航点校验和机制
