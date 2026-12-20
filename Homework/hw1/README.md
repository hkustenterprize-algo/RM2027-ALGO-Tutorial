# 小作业 1：RM2027 赛场多机联动模拟器（哨兵 × 雷达 × 步兵）

## 目标

在 RoboMaster 2027 超级对抗赛的对抗中，己方**雷达站**持续识别敌方**步兵**位置、累计被标记进度并触发易伤，同时向己方**哨兵**发送高威胁目标预警；哨兵则结合雷达预警、指挥手手动指令以及 5 秒姿态切换冷却规则，在**移动（`MOVE`）**、**进攻（`ATTACK`）**和**防御（`DEFENSE`）**之间动态决策（详见 [比赛规则手册](../RoboMaster%202027%20机甲大师超级对抗赛比赛规则手册V1.0.0（20261015）.pdf) 5.7.2 与 5.7.4 节）。

假设在正式接入 ROS 2 之前，我们需要先在本地搭建一个轻量级的**赛场多机联动模拟器**，验证雷达标记算法、哨兵姿态状态机以及多机协同逻辑。本目录已提供基础骨架 [arena_sim.cpp](arena_sim.cpp)（内含 `RM2027` 命名空间、枚举与结构体、`Robot` 基类、通用模板类 `HistoryBuffer<T>` 以及预设仿真事件队列），请按以下要求补全实现，并编写一键编译检测脚本 `run.sh`。

---

## 任务要求

全程**禁止**使用裸指针 `new` / `delete`，不要在文件顶层使用 `using namespace RM2027;` 或 `using namespace std;`，也不要修改 `buildSimulationEvents()` 中的预设事件序列。

### 1. 敌方步兵类 `Infantry : public Robot`（规则手册 5.7.4）

- 构造函数：`Infantry(int id, double x, double y)`，初始化列表中调用 `Robot(id, x, y)`，初始化 `P = 0.0`、`x = 0.0`，打印构造日志；析构函数打印析构日志。
- `MarkAccuracy updateRadarMark(double est_x, double est_y)`：
  1. 计算定位误差 `d = distanceTo(est_x, est_y)`：
     - `d < 0.8` -> `ACCURATE`（准确）
     - `0.8 <= d < 1.6` -> `SEMI_ACCURATE`（半准确）
     - `d >= 1.6` -> `ERROR`（错误）
  2. 按规则手册 **表 5-29** 先更新 `x`，再更新 `P`：
     - 准确：若上次为准确或半准确，`x = x + 1.0`；否则 `x = 1.0`
     - 半准确：若上次为准确或半准确，`x = x + 0.5`；否则 `x = 0.5`
     - 错误：若上次为错误，`x = x - 0.8`；否则 `x = -0.8`
     - `P = clamp(P + x, 0.0, 150.0)`
- `double markProgress() const`：返回当前 `P`。
- `int vulnerablePercent() const`：按 **表 5-30** 返回易伤百分比（`P < 100` -> `0`，`100 <= P < 120` -> `15`，`P >= 120` -> `20`）。

### 2. 己方哨兵类 `Sentry : public Robot`（规则手册 5.7.2）

- 常量：`kCooldownMs = 5000`（5 秒冷却）、`kEngageRangeM = 6.0`（6 米自动集火警戒距离）。
- 构造函数：`Sentry(int id, double x, double y)`，初始化列表中调用 `Robot(id, x, y)`，初始姿态为 `Posture::MOVE`，打印构造日志；析构函数打印析构日志。
- `SwitchResult switchPosture(int time_ms, Posture target)`：严格按以下顺序判定：
  1. **时间合法性**：`time_ms >= 0` 且（若已有有效请求）`time_ms >= last_valid_time_ms_`；否则返回 `INVALID_TIME`，**不修改任何成员变量**。
  2. **记录有效请求时间**：更新 `last_valid_time_ms_ = time_ms`。
  3. **重复姿态**：若 `target == current_posture_`，返回 `REJECTED_SAME_MODE`，**不更新** `last_switch_time_ms_`。
  4. **冷却时间**：**首次成功切换**不受冷却限制；之后两次成功切换至少间隔 `5000 ms`（恰好 `5000 ms` 允许切换），否则返回 `REJECTED_COOLDOWN`，**不更新** `last_switch_time_ms_`。
  5. **执行切换**：更新 `current_posture_` 和 `last_switch_time_ms_`，返回 `ACCEPTED`。
- `bool shouldEngageTarget(const RadarAlert& alert) const`：当 `alert.vulnerable_pct >= 15` 且目标距哨兵直线距离 `< 6.0m` 时返回 `true`。
- 辅助函数：`currentPosture() const`、姿态/结果转字符串，以及默认效果摘要（仅 `ACCEPTED` 时打印）：
  - `ATTACK`：3 倍热量冷却增益、底盘功率上限降为原来的 1/2、25% 易伤
  - `DEFENSE`：50% 防御增益、底盘功率上限降为原来的 1/2、热量冷却速率降为原来的 1/3
  - `MOVE`：1.5 倍底盘功率增益、25% 易伤、热量冷却速率降为原来的 1/3

### 3. 己方雷达类 `Radar : public Robot`

- 构造函数：`Radar(int id, double x, double y, std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel)`，调用 `Robot(id, x, y)` 并保存共享预警信道 `alert_channel_`，打印构造日志；析构函数打印析构日志。
- `bool processReport(int time_ms, const std::shared_ptr<Infantry>& target, double est_x, double est_y, RadarAlert& out_alert)`：
  - 调用 `target->updateRadarMark(est_x, est_y)` 更新进度 `P`。
  - 若 `target->vulnerablePercent() > 0`（即 `P >= 100`），写入 `out_alert` 并存入 `alert_channel_`，返回 `true`；否则返回 `false`。

### 4. `main()` 联动与统计流程

1. **初始化赛场对象**：
   - 使用 `std::make_unique<RM2027::Sentry>(7, 5.0, 5.0)` 创建哨兵并用 `std::move` 转移给 `sentry`，检查原指针为 `nullptr` 并打印确认。
   - 创建共享预警信道 `alert_channel`（`std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>>`），打印初始 `use_count()`（`1`）；再创建 `std::unique_ptr<RM2027::Radar>(9, 0.0, 0.0, alert_channel)`，再次打印 `alert_channel.use_count()`（`2`）。
   - 用 `std::vector<std::shared_ptr<RM2027::Infantry>>` 管理敌方 3 号 `(8.0, 5.0)` 与 4 号 `(15.0, 15.0)` 步兵。
   - 创建切换日志缓冲区 `RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log`。
2. **事件驱动联动**：
   - 使用 `for (const auto& ev : RM2027::buildSimulationEvents())` 遍历事件：
     - `RADAR_REPORT`：找到目标步兵并调用 `radar->processReport(...)`；若返回 `true` 且 `sentry->shouldEngageTarget(alert)` 为 `true`，自动请求哨兵切至 `Posture::ATTACK` 并记入 `switch_log`（`source = "RADAR_AUTO"`）。
     - `MANUAL_POSTURE`：执行手动姿态切换并记入 `switch_log`（`source = "MANUAL"`）。
3. **Lambda 日志回放、统计与释放观察**：
   - 编写**按值捕获**哨兵编号的打印 Lambda（输出时间、来源、请求姿态、结果、当前姿态；仅 `ACCEPTED` 时打印默认效果摘要）。
   - 编写**按引用捕获** 4 个计数器的统计 Lambda，遍历 `switch_log.items()` 完成回放与统计。
   - 打印切换统计汇总、雷达累计预警条数以及两台敌方步兵最终 `P` 与易伤比例。
   - 依次调用 `radar.reset()` 和 `alert_channel.reset()`，打印 `alert_channel.use_count()` 的 `2 -> 1 -> 0` 变化。

---

## 预期验收结果

哨兵共产生 **10 条**姿态切换记录：

| 序号 | 时间 (ms) | 触发来源 | 请求姿态 | 预期结果 | 处理后姿态 | 说明 |
|---:|---:|---|---|---|---|---|
| 1 | `0` | `MANUAL` | `MOVE` | `REJECTED_SAME_MODE` | `MOVE` | 初始即为 `MOVE` |
| 2 | `2800` | `RADAR_AUTO` | `ATTACK` | `ACCEPTED` | `ATTACK` | 3 号步兵 `P=105.0`（15% 易伤）且距哨兵 `3.0m < 6.0m`，首次切换成功 |
| 3 | `3000` | `RADAR_AUTO` | `ATTACK` | `REJECTED_SAME_MODE` | `ATTACK` | 3 号步兵 `P=120.0`（20% 易伤），哨兵已在 `ATTACK` |
| 4 | `4000` | `RADAR_AUTO` | `ATTACK` | `REJECTED_SAME_MODE` | `ATTACK` | 报错坐标后 `P=119.2`（15% 易伤），仍在 `ATTACK` |
| 5 | `4200` | `RADAR_AUTO` | `ATTACK` | `REJECTED_SAME_MODE` | `ATTACK` | 再次报错后 `P=117.6`（15% 易伤），仍在 `ATTACK` |
| 6 | `5000` | `MANUAL` | `DEFENSE` | `REJECTED_COOLDOWN` | `ATTACK` | 距 `2800ms` 不足 5000ms |
| 7 | `7800` | `MANUAL` | `DEFENSE` | `ACCEPTED` | `DEFENSE` | 距 `2800ms` 恰好 5000ms，切换成功 |
| 8 | `7200` | `MANUAL` | `MOVE` | `INVALID_TIME` | `DEFENSE` | 时间倒退，不改变任何状态 |
| 9 | `-500` | `MANUAL` | `ATTACK` | `INVALID_TIME` | `DEFENSE` | 时间为负，不改变任何状态 |
| 10 | `12800` | `MANUAL` | `MOVE` | `ACCEPTED` | `MOVE` | 距 `7800ms` 恰好 5000ms，切换成功 |

最终状态汇总预期：

- **哨兵切换统计（共 10 条）**：`ACCEPTED: 3`、`REJECTED_COOLDOWN: 1`、`REJECTED_SAME_MODE: 4`、`INVALID_TIME: 2`。
- **雷达累计发送预警**：`4` 条。
- **敌方步兵最终状态**：
  - Infantry 3：`P = 117.6`，易伤 `15%`
  - Infantry 4：`P = 3.5`，易伤 `0%`

---

## 编译、脚本与验收

### 1. 编写 `run.sh`

```bash
#!/bin/bash
set -e

g++ -std=c++17 -Wall -Wextra -g -O0 -fsanitize=address -fno-omit-frame-pointer arena_sim.cpp -o arena_sim
ASAN_OPTIONS=detect_leaks=1 ./arena_sim
```

### 2. 两种方式执行脚本

```bash
bash run.sh

chmod +x run.sh
./run.sh
```

### 3. 验收清单

- [ ] 编译 **0 error、0 warning**，AddressSanitizer 运行 **无内存泄漏**。
- [ ] 能看到 `unique_ptr` 转移后原指针为 `nullptr`，以及 `alert_channel` 引用计数按 `1 -> 2 -> 1 -> 0` 变化。
- [ ] 10 条哨兵切换记录、统计汇总（`3 / 1 / 4 / 2`）、雷达预警数（`4`）及两台步兵的最终 `P`（`117.6` / `3.5`）与上表一致。
- [ ] 程序结束时 4 台机器人均自动触发子类与基类析构（RAII 生效）。

---

## Bonus（选做）

1. **雷达数据中断自动衰减（规则手册 5.7.4）**：为每台敌方步兵记录上次收到雷达上报的时间戳；累计每 `500 ms` 未收到数据时，自动触发一次 `ERROR` 判定并按表 5-29 衰减 `x` 和 `P`。
2. **哨兵姿态累计使用时间衰减（规则手册 5.7.2 表 5-28）**：单独新建一台哨兵实例，统计各姿态累计使用时间，切出再切回继续累加，超过 `180 s` 后输出下降后的效果摘要。

---

## 提交

提交以下文件，**不要**提交编译生成的可执行文件 `arena_sim`：

- `arena_sim.cpp`（及其他自行编写的 `.hpp` / `.cpp` 源文件）
- `run.sh`
