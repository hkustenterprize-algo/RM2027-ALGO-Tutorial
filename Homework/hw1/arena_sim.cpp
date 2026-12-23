#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace RM2027 {

// 哨兵三种姿态（已提供）
enum class Posture { MOVE, ATTACK, DEFENSE };

// 姿态切换结果（已提供）
enum class SwitchResult {
  ACCEPTED,
  REJECTED_COOLDOWN,
  REJECTED_SAME_MODE,
  INVALID_TIME
};

// 雷达单次识别准确度等级（规则手册 5.7.4，已提供）
enum class MarkAccuracy {
  ACCURATE,      // d < 0.8m
  SEMI_ACCURATE, // 0.8m <= d < 1.6m
  ERROR          // d >= 1.6m
};

// 仿真事件类型（已提供）
enum class EventType {
  RADAR_REPORT,  // 雷达上报敌方步兵坐标
  MANUAL_POSTURE // 指挥手下发哨兵姿态切换请求
};

// 雷达发给哨兵的预警消息（已提供）
struct RadarAlert {
  int time_ms;
  int target_id;
  double target_x;
  double target_y;
  double mark_progress;
  int vulnerable_pct; // 0 / 15 / 20
};

// 哨兵姿态切换日志记录（已提供）
struct SwitchRecord {
  int time_ms;
  Posture requested;
  SwitchResult result;
  Posture current_after;
  std::string source; // "MANUAL" / "RADAR_AUTO"
  std::string description;
};

// 赛场仿真事件（已提供）
struct SimEvent {
  int time_ms;
  EventType type;
  int target_id = 0;
  double x = 0.0;
  double y = 0.0;
  Posture posture = Posture::MOVE;
};

// 基类 Robot（已提供）：所有机器人/站点的通用属性（编号 + 平面坐标）
class Robot {
public:
  explicit Robot(int id, double x = 0.0, double y = 0.0)
      : id_(id), x_(x), y_(y) {
    std::cout << "[Robot " << id_ << "] 构造 pos=(" << x_ << ", " << y_
              << ")\n";
  }

  ~Robot() { std::cout << "[Robot " << id_ << "] 析构\n"; }

  int id() const { return id_; }
  double x() const { return x_; }
  double y() const { return y_; }

  double distanceTo(double tx, double ty) const {
    const double dx = x_ - tx;
    const double dy = y_ - ty;
    return std::sqrt(dx * dx + dy * dy);
  }

private:
  int id_;
  double x_;
  double y_;
};

// 通用模板缓冲区（已提供）
template <typename T> class HistoryBuffer {
public:
  void add(const T &item) { data_.push_back(item); }
  std::size_t size() const { return data_.size(); }
  const std::vector<T> &items() const { return data_; }

private:
  std::vector<T> data_;
};

// TODO 1: 定义子类 Infantry（公有继承自 Robot）
//   - 维护被标记进度 P (mark_progress_ in [0, 150])、影响值 x (mark_delta_)
//   及上次标记准确度
//   - 实现 MarkAccuracy updateRadarMark(double est_x, double
//   est_y)（按规则手册 5.7.4 表 5-29）
//   - 实现 double markProgress() const 与 int vulnerablePercent() const（按表
//   5-30 返回 0 / 15 / 20）
class Infantry : public Robot {
private:
  int kTimeout = 500;
  double P = 0.0;
  double mark_delta_ = 0.0;
  MarkAccuracy last_accuracy = MarkAccuracy::ERROR;
  int last_radar_ms = -1;

public:
  Infantry(int id, double x = 0.0, double y = 0.0) : Robot(id, x, y){};
  MarkAccuracy updateRadarMark(int time_ms, double est_x, double est_y) {
    double d = distanceTo(est_x, est_y);
    MarkAccuracy accuracy;
    if (last_radar_ms >= 0 && time_ms - last_radar_ms >= kTimeout) {
      int delta = time_ms - last_radar_ms;
      do {
        accuracy = MarkAccuracy::ERROR;
        mark_delta_ =
            last_accuracy < MarkAccuracy::ERROR ? -0.8 : mark_delta_ - 0.8;

        P = std::clamp(P + mark_delta_, 0.0, 150.0);

        last_accuracy = accuracy;
        delta -= kTimeout;
      } while (delta >= kTimeout);
    }

    if (d >= 1.6) {
      accuracy = MarkAccuracy::ERROR;
      mark_delta_ =
          last_accuracy < MarkAccuracy::ERROR ? -0.8 : mark_delta_ - 0.8;
    } else if (d >= 0.8) {
      accuracy = MarkAccuracy::SEMI_ACCURATE;
      mark_delta_ =
          last_accuracy < MarkAccuracy::ERROR ? mark_delta_ + 0.5 : 0.5;
    } else {
      accuracy = MarkAccuracy::ACCURATE;
      mark_delta_ =
          last_accuracy < MarkAccuracy::ERROR ? mark_delta_ + 1.0 : 1.0;
    }

    P = std::clamp(P + mark_delta_, 0.0, 150.0);

    last_accuracy = accuracy;
    last_radar_ms = time_ms;

    return accuracy;
  }
  double markProgress() const { return P; };
  int vulnerablePercent() const {
    if (P < 100)
      return 0;
    else if (P < 120)
      return 15;
    else
      return 20;
  };
};

// TODO 2: 定义子类 Sentry（公有继承自 Robot）
//   - 常量：kCooldownMs = 5000，kEngageRangeM = 6.0
//   - 实现 SwitchResult switchPosture(int time_ms, Posture target)（5
//   步切换规则）
//   - 实现 bool shouldEngageTarget(const RadarAlert& alert) const（易伤 >=
//   15% 且距离 < 6.0m）
//   - 实现姿态/结果字符串转换及默认效果摘要辅助函数
class Sentry : public Robot {
public:
  Sentry(int id, double x = 0.0, double y = 0.0, bool check_decrease = false)
      : Robot(id, x, y), check_decrease(check_decrease){};
  SwitchResult switchPosture(int time_ms, Posture target) {
    if (time_ms < 0 || time_ms < last_valid_ms)
      return SwitchResult::INVALID_TIME;

    last_valid_ms = time_ms;
    int idx_before = static_cast<int>(posture_);
    decreased[idx_before] =
        time_ms - countdowns[idx_before] > kDecreaseMs && check_decrease;

    if (target == posture_)
      return SwitchResult::REJECTED_SAME_MODE;

    if (last_switch_ms >= 0 && time_ms - last_switch_ms < kCooldownMs)
      return SwitchResult::REJECTED_COOLDOWN;

    countdowns[idx_before] = time_ms - countdowns[idx_before];

    posture_ = target;
    last_switch_ms = time_ms;

    int idx_after = static_cast<int>(posture_);
    countdowns[idx_after] = time_ms - countdowns[idx_after];

    return SwitchResult::ACCEPTED;
  };

  bool shouldEngageTarget(const RadarAlert &alert) const {
    double d = distanceTo(alert.target_x, alert.target_y);
    if (alert.vulnerable_pct >= 15 && d < kEngageRangeM) {
      return true;
    }
    return false;
  };

  bool isDecreased() {
    int idx = static_cast<int>(posture_);
    return decreased[idx];
  }

  Posture currentPosture() const { return posture_; }

  static std::string postureToString(Posture pos) {
    std::string msg = "";

    switch (pos) {
    case Posture::ATTACK:
      msg = "ATTACK";
      break;
    case Posture::DEFENSE:
      msg = "DEFENSE";
      break;
    case Posture::MOVE:
      msg = "MOVE";
      break;
    }

    return msg;
  }

  std::string postureDescription() {
    std::string msg = "";
    int idx = static_cast<int>(posture_);

    switch (posture_) {
    case Posture::ATTACK:
      msg = decreased[idx]
                ? "(已下降) 获得 2 倍热量冷却增益, 底盘功率上限降为原来的 1/2, "
                  "获得 25% "
                  "易伤"
                : "3 倍热量冷却增益、底盘功率上限降为原来的 1/2、25% 易伤";
      break;
    case Posture::DEFENSE:
      msg = decreased[idx]
                ? "(已下降) 获得 25% 防御增益,底盘功率上限降为原来的 1/2, "
                  "热量冷却速率降为原来的 1/3"
                : "50% 防御增益、底盘功率上限降为原来的 "
                  "1/2、热量冷却速率降为原来的 "
                  "1/3";
      break;
    case Posture::MOVE:
      msg = decreased[idx]
                ? "(已下降) 获得 1.2 倍底盘功率增益, 获得 25% 易伤, "
                  "热量冷却速率降为原来的 1/3"
                : "1.5 倍底盘功率增益、25% 易伤、热量冷却速率降为原来的 1/3";
      break;
    }
    return msg;
  }

  static std::string resultToString(SwitchResult result) {
    std::string msg = "";
    switch (result) {
    case SwitchResult::ACCEPTED:
      msg = "ACCEPTED";
      break;
    case SwitchResult::INVALID_TIME:
      msg = "INVALID_TIME";
      break;
    case SwitchResult::REJECTED_COOLDOWN:
      msg = "REJECTED_COOLDOWN";
      break;
    case SwitchResult::REJECTED_SAME_MODE:
      msg = "REJECTED_SAME_MODE";
      break;
    }

    return msg;
  }

private:
  int kCooldownMs = 5000;
  double kEngageRangeM = 6.0;
  int kDecreaseMs = 180000;
  bool decreased[3] = {false, false, false};
  bool check_decrease = false;
  int last_valid_ms = -1;
  int last_switch_ms = -1;
  int countdowns[3] = {0, 0, 0};
  Posture posture_ = Posture::MOVE;
};
// TODO 3: 定义子类 Radar（公有继承自 Robot）
//   - 构造时接收 std::shared_ptr<HistoryBuffer<RadarAlert>> 共享预警信道
//   - 实现 processReport(int time_ms, const std::shared_ptr<Infantry>&
//   target,
//                        double est_x, double est_y, RadarAlert& out_alert)
//     更新目标进度 P，若目标进入易伤状态（vulnerablePercent() >
//     0），写入共享信道并返回 true

class Radar : public Robot {
private:
  std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel;

public:
  Radar(std::shared_ptr<HistoryBuffer<RadarAlert>> channel, int id,
        double x = 0.0, double y = 0.0)
      : Robot(id, x, y), alert_channel(channel) {
    std::cout << "Construct Radar." << std::endl;
  };
  ~Radar() { std::cout << "Destruct Radar." << std::endl; }
  bool processReport(int time_ms, const std::shared_ptr<Infantry> &target,
                     double est_X, double est_y, RadarAlert &out_alert) {
    target->updateRadarMark(time_ms, est_X, est_y);
    int vulnerable_pct = target->vulnerablePercent();
    if (vulnerable_pct > 0) {
      out_alert.target_id = target->id();
      out_alert.target_x = target->x();
      out_alert.target_y = target->y();
      out_alert.vulnerable_pct = vulnerable_pct;
      out_alert.mark_progress = target->markProgress();
      out_alert.time_ms = time_ms;

      alert_channel->add(out_alert);
      return true;
    }
    return false;
  };
};

// 预设仿真事件序列（已提供，请勿修改）
inline std::vector<SimEvent> buildSimulationEvents() {
  std::vector<SimEvent> events;

  // 1. t=0ms: 手动请求 MOVE
  events.push_back(
      SimEvent{0, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});

  // 2. t=200ms ~ 3000ms (5Hz, 15帧): 准确识别近处敌方 3 号步兵 (8.0, 5.0)
  for (int i = 1; i <= 15; ++i) {
    events.push_back(
        SimEvent{i * 200, EventType::RADAR_REPORT, 3, 8.2, 5.1, Posture::MOVE});
  }

  // 3. t=3200ms, 3400ms, 3600ms: 对远处敌方 4 号步兵 (15.0, 15.0) 进行 2
  // 次半准确 + 1 次准确标记
  events.push_back(
      SimEvent{3200, EventType::RADAR_REPORT, 4, 16.0, 15.0, Posture::MOVE});
  events.push_back(
      SimEvent{3400, EventType::RADAR_REPORT, 4, 16.0, 15.0, Posture::MOVE});
  events.push_back(
      SimEvent{3600, EventType::RADAR_REPORT, 4, 15.2, 15.1, Posture::MOVE});

  // 4. t=4000ms, 4200ms: 对 3 号步兵上报错误坐标 (0.0, 0.0) -> 两次错误衰减
  events.push_back(
      SimEvent{4000, EventType::RADAR_REPORT, 3, 0.0, 0.0, Posture::MOVE});
  events.push_back(
      SimEvent{4200, EventType::RADAR_REPORT, 3, 0.0, 0.0, Posture::MOVE});

  // 5. t=5000ms / 7800ms: 手动请求 DEFENSE
  events.push_back(
      SimEvent{5000, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::DEFENSE});
  events.push_back(
      SimEvent{7800, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::DEFENSE});

  // 6. t=7200ms / -500ms: 时间倒退与负时间
  events.push_back(
      SimEvent{7200, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});
  events.push_back(
      SimEvent{-500, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::ATTACK});

  // 7. t=12800ms: 手动请求 MOVE
  events.push_back(
      SimEvent{12800, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});

  return events;
}

} // namespace RM2027

void record(RM2027::HistoryBuffer<RM2027::SwitchRecord> &switch_log,
            const std::unique_ptr<RM2027::Sentry> &sentry,
            const RM2027::SwitchResult &result, int time_ms, std::string source,
            RM2027::Posture requested) {

  RM2027::SwitchRecord record;
  record.source = source;
  record.current_after = sentry->currentPosture();
  record.requested = requested;
  record.result = result;
  record.time_ms = time_ms;
  record.description = sentry->postureDescription();

  switch_log.add(record);
}

int main() {
  std::cout << std::fixed << std::setprecision(1);

  // TODO 4: 初始化赛场对象（严禁裸 new/delete）：
  //   1) 用 std::unique_ptr 创建 7 号哨兵 (5.0, 5.0)，用 std::move
  //   转移所有权并检查原指针为 nullptr 2) 创建共享预警信道
  //   std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>>
  //   alert_channel，
  //      用 std::unique_ptr 创建 9 号雷达 (0.0, 0.0, alert_channel)，打印
  //      alert_channel.use_count() (1 -> 2)
  //   3) 用 std::vector<std::shared_ptr<RM2027::Infantry>> 管理敌方 3 号
  //   (8.0, 5.0) 和 4 号 (15.0, 15.0) 步兵 4) 创建切换日志缓冲区
  //   RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log
  auto sentry7 = std::make_unique<RM2027::Sentry>(7, 5.0, 5.0);
  auto sentry7_2 = std::move(sentry7);
  if (sentry7 == nullptr)
    std::cout << "unique_ptr 转移后变为 nullptr" << std::endl;
  auto sentry10 = std::make_unique<RM2027::Sentry>(10, 5.0, 5.0, true);

  auto alert_channel =
      std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
  std::cout << "alert_channel.use_count(): " << alert_channel.use_count()
            << std::endl;
  auto radar = std::make_unique<RM2027::Radar>(alert_channel, 9, 0.0, 0.0);
  std::cout << "alert_channel.use_count(): " << alert_channel.use_count()
            << std::endl;

  auto enermies = std::vector<std::shared_ptr<RM2027::Infantry>>();
  auto enermy3 = std::make_shared<RM2027::Infantry>(3, 8.0, 5.0);
  auto enermy4 = std::make_shared<RM2027::Infantry>(4, 15.0, 15.0);
  enermies.push_back(enermy3);
  enermies.push_back(enermy4);

  RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log_7;
  RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log_10;

  // TODO 5: 使用 for (const auto& ev : RM2027::buildSimulationEvents())
  // 驱动事件循环：
  //   - RADAR_REPORT: 查找目标步兵 -> 调用 radar->processReport(...) ->
  //   若产生预警且 sentry->shouldEngageTarget(alert) 为真，
  //                   自动触发哨兵切 ATTACK 并记入
  //                   switch_log（source="RADAR_AUTO"）
  //   - MANUAL_POSTURE: 执行手动姿态切换并记入 switch_log（source="MANUAL"）
  for (const auto &ev : RM2027::buildSimulationEvents()) {
    switch (ev.type) {
    case (RM2027::EventType::RADAR_REPORT): {
      std::shared_ptr<RM2027::Infantry> target = nullptr;
      for (const auto &enermy : enermies) {
        if (enermy->id() == ev.target_id) {
          target = enermy;
          break;
        }
      }
      if (target != nullptr) {
        RM2027::RadarAlert alert;
        bool sign = radar->processReport(ev.time_ms, target, ev.x, ev.y, alert);
        if (sign && sentry7_2->shouldEngageTarget(alert)) {
          RM2027::SwitchResult result =
              sentry7_2->switchPosture(ev.time_ms, RM2027::Posture::ATTACK);

          record(switch_log_7, sentry7_2, result, ev.time_ms, "RADAR_AUTO",
                 RM2027::Posture::ATTACK);
        }
        if (sign && sentry10->shouldEngageTarget(alert)) {
          RM2027::SwitchResult result =
              sentry10->switchPosture(ev.time_ms, RM2027::Posture::ATTACK);
          record(switch_log_10, sentry10, result, ev.time_ms, "RADAR_AUTO",
                 RM2027::Posture::ATTACK);
        }
      }
      break;
    }
    case (RM2027::EventType::MANUAL_POSTURE): {
      RM2027::SwitchResult result_7 =
          sentry7_2->switchPosture(ev.time_ms, ev.posture);

      record(switch_log_7, sentry7_2, result_7, ev.time_ms, "MANUAL",
             ev.posture);

      RM2027::SwitchResult result_10 =
          sentry10->switchPosture(ev.time_ms, ev.posture);

      record(switch_log_10, sentry10, result_10, ev.time_ms, "MANUAL",
             ev.posture);

      break;
    }
    }
  }

  // TODO 6: Lambda 日志回放与最终汇总：
  //   - 编写按值捕获哨兵编号的打印 Lambda（ACCEPTED 时打印默认效果摘要）
  //   - 编写按引用捕获 4 个计数器的统计 Lambda，遍历 switch_log.items()
  //   回放并统计
  //   - 输出切换统计汇总、雷达累计预警条数、两台敌方步兵最终 P 与易伤
  //   - 依次调用 radar.reset() 和 alert_channel.reset()，观察
  //   alert_channel.use_count() (2 -> 1 -> 0)

  const int sentry_id_7 = sentry7_2->id();
  const int sentry_id_10 = sentry10->id();
  const auto print_record = [](const RM2027::SwitchRecord &record, int id) {
    std::cout << "[Sentry " << id << "] t=" << record.time_ms
              << "ms source=" << record.source << " requested="
              << RM2027::Sentry::postureToString(record.requested)
              << " result=" << RM2027::Sentry::resultToString(record.result)
              << " current="
              << RM2027::Sentry::postureToString(record.current_after);
    if (record.result == RM2027::SwitchResult::ACCEPTED) {
      std::cout << " 默认效果: " << record.description;
    }
    std::cout << '\n';
  };

  int accepted = 0;
  int rejected_cooldown = 0;
  int rejected_same_mode = 0;
  int invalid_time = 0;
  const auto replay_and_count =
      [&accepted, &rejected_cooldown, &rejected_same_mode, &invalid_time](
          const RM2027::HistoryBuffer<RM2027::SwitchRecord> &switch_log,
          const auto print_record, int id) {
        for (const auto &record : switch_log.items()) {
          print_record(record, id);
          switch (record.result) {
          case RM2027::SwitchResult::ACCEPTED:
            ++accepted;
            break;
          case RM2027::SwitchResult::REJECTED_COOLDOWN:
            ++rejected_cooldown;
            break;
          case RM2027::SwitchResult::REJECTED_SAME_MODE:
            ++rejected_same_mode;
            break;
          case RM2027::SwitchResult::INVALID_TIME:
            ++invalid_time;
            break;
          }
        }
      };
  replay_and_count(switch_log_7, print_record, sentry_id_7);
  std::cout << "切换统计汇总: ACCEPTED=" << accepted
            << ", REJECTED_COOLDOWN=" << rejected_cooldown
            << ", REJECTED_SAME_MODE=" << rejected_same_mode
            << ", INVALID_TIME=" << invalid_time << '\n';
  std::cout << "雷达累计预警条数: " << alert_channel->size() << '\n';
  for (const auto &enemy : enermies) {
    std::cout << "[Infantry " << enemy->id()
              << "](已计算雷达自动衰减) 最终 P=" << enemy->markProgress()
              << ", 易伤=" << enemy->vulnerablePercent() << "%\n";
  }
  std::cout << "=====================\n";
  accepted = 0;
  rejected_cooldown = 0;
  rejected_same_mode = 0;
  invalid_time = 0;
  replay_and_count(switch_log_10, print_record, sentry_id_10);

  std::cout << "alert_channel.use_count(): " << alert_channel.use_count()
            << '\n';
  radar.reset();
  std::cout << "alert_channel.use_count(): " << alert_channel.use_count()
            << '\n';
  alert_channel.reset();
  std::cout << "alert_channel.use_count(): " << alert_channel.use_count()
            << '\n';

  return 0;
}
