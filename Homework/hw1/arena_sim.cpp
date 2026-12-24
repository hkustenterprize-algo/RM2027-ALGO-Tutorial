#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace RM2027
{

// 哨兵三种姿态（已提供）
enum class Posture
{
    MOVE,
    ATTACK,
    DEFENSE
};

// 姿态切换结果（已提供）
enum class SwitchResult
{
    ACCEPTED,
    REJECTED_COOLDOWN,
    REJECTED_SAME_MODE,
    INVALID_TIME
};

// 雷达单次识别准确度等级（规则手册 5.7.4，已提供）
enum class MarkAccuracy
{
    ACCURATE,       // d < 0.8m
    SEMI_ACCURATE,  // 0.8m <= d < 1.6m
    ERROR           // d >= 1.6m
};

// 仿真事件类型（已提供）
enum class EventType
{
    RADAR_REPORT,    // 雷达上报敌方步兵坐标
    MANUAL_POSTURE   // 指挥手下发哨兵姿态切换请求
};

// 雷达发给哨兵的预警消息（已提供）
struct RadarAlert
{
    int time_ms;
    int target_id;
    double target_x;
    double target_y;
    double mark_progress;
    int vulnerable_pct;  // 0 / 15 / 20
};

// 哨兵姿态切换日志记录（已提供）
struct SwitchRecord
{
    int time_ms;
    Posture requested;
    SwitchResult result;
    Posture current_after;
    std::string source;  // "MANUAL" / "RADAR_AUTO"
};

// 赛场仿真事件（已提供）
struct SimEvent
{
    int time_ms;
    EventType type;
    int target_id = 0;
    double x = 0.0;
    double y = 0.0;
    Posture posture = Posture::MOVE;
};

// 基类 Robot（已提供）：所有机器人/站点的通用属性（编号 + 平面坐标）
class Robot
{
public:
    explicit Robot(int id, double x = 0.0, double y = 0.0) : id_(id), x_(x), y_(y)
    {
        std::cout << "[Robot " << id_ << "] 构造 pos=(" << x_ << ", " << y_ << ")\n";
    }

    ~Robot()
    {
        std::cout << "[Robot " << id_ << "] 析构\n";
    }

    int id() const { return id_; }
    double x() const { return x_; }
    double y() const { return y_; }

    double distanceTo(double tx, double ty) const
    {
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
template <typename T>
class HistoryBuffer
{
public:
    void add(const T& item) { data_.push_back(item); }
    std::size_t size() const { return data_.size(); }
    const std::vector<T>& items() const { return data_; }

private:
    std::vector<T> data_;
};

// TODO 1: 定义子类 Infantry（公有继承自 Robot）
//   - 维护被标记进度 P (mark_progress_ in [0, 150])、影响值 x (mark_delta_) 及上次标记准确度
//   - 实现 MarkAccuracy updateRadarMark(double est_x, double est_y)（按规则手册 5.7.4 表 5-29）
//   - 实现 double markProgress() const 与 int vulnerablePercent() const（按表 5-30 返回 0 / 15 / 20）

class Infantry : public Robot
{
    public:
        static constexpr int kRadarTimeoutMs = 500;

        Infantry(int id, double x = 0.0, double y = 0.0) : Robot(id, x, y)
        {
            std::cout << "[Infantry " << id << "] 构造 pos=(" << x << ", " << y << ")\n";
        }

        ~Infantry()
        {
            std::cout << "[Infantry " << id() << "] 析构\n";
        }

        MarkAccuracy updateRadarMark(double est_x, double est_y)
        {
            double d = distanceTo(est_x, est_y);
            MarkAccuracy accuracy;
            if (d < 0.8) {
                accuracy = MarkAccuracy::ACCURATE;
            } else if (d < 1.6) {
                accuracy = MarkAccuracy::SEMI_ACCURATE;
            } else {
                accuracy = MarkAccuracy::ERROR;
            }

            applyAccuracy(accuracy);
            return accuracy;
        }

        double markProgress() const {return mark_progress_;}

        int vulnerablePercent() const 
        {
            if (mark_progress_ >= 120.0) {
                return 20;
            } else if (mark_progress_ >= 100.0) {
                return 15;
            } else {
                return 0;
            }
        }

    void findRadarareport(int time_ms)
    {
        last_report_time_ms_ = time_ms;
        has_report_ = true;
    }

    int applyDataTimeout(int now_ms)
    {
        if (!has_report_)
        {
            return 0;
        }

        int decay_count = 0;
        while (now_ms - last_report_time_ms_ >= kRadarTimeoutMs)
        {
            applyAccuracy(MarkAccuracy::ERROR);
            last_report_time_ms_ += kRadarTimeoutMs;
            ++decay_count;
        }
        return decay_count;
    }

    void applyAccuracy(MarkAccuracy accuracy)
    {
        if (accuracy == MarkAccuracy::ACCURATE) {
                if (last_accuracy_ == MarkAccuracy::ACCURATE || last_accuracy_ == MarkAccuracy::SEMI_ACCURATE) {
                    mark_delta_ += 1.0;
                } else {
                    mark_delta_ = 1.0;
                }
            } else if (accuracy == MarkAccuracy::SEMI_ACCURATE) {
                if (last_accuracy_ == MarkAccuracy::ACCURATE || last_accuracy_ == MarkAccuracy::SEMI_ACCURATE) {
                    mark_delta_ += 0.5;
                } else {
                    mark_delta_ = 0.5;
                }
            } else if (accuracy == MarkAccuracy::ERROR) {
                if (last_accuracy_ == MarkAccuracy::ERROR) {
                    mark_delta_ += -0.8;
                } else {
                    mark_delta_ = -0.8;
                }
            }

        mark_progress_ += mark_delta_;
        mark_progress_ = std::clamp(mark_progress_, 0.0, 150.0);
        last_accuracy_ = accuracy;
    }

    private:
        double mark_progress_ = 0.0;
        double mark_delta_ = 0.0;
        MarkAccuracy last_accuracy_ = MarkAccuracy::ERROR;
        int last_report_time_ms_ = 0;
        bool has_report_ = false;

};
// TODO 2: 定义子类 Sentry（公有继承自 Robot）
//   - 常量：kCooldownMs = 5000，kEngageRangeM = 6.0
//   - 实现 SwitchResult switchPosture(int time_ms, Posture target)（5 步切换规则）
//   - 实现 bool shouldEngageTarget(const RadarAlert& alert) const（易伤 >= 15% 且距离 < 6.0m）
//   - 实现姿态/结果字符串转换及默认效果摘要辅助函数

class Sentry : public Robot
{
    public:
        static constexpr int kCooldownMs = 5000;
        static constexpr double kEngageRangeM = 6.0;
        static constexpr int kPostureDecayMs = 180000;

        Sentry(int id, double x = 0.0, double y = 0.0) : Robot(id, x, y)
        {
            std::cout << "[Sentry " << id << "] 构造 pos=(" << x << ", " << y << ")\n";
        }

        ~Sentry()
        {
            std::cout << "[Sentry " << id() << "] 析构\n";
        }

        SwitchResult switchPosture(int time_ms, Posture target)
        {
            if (time_ms < 0 || (has_vaild_time_ && time_ms < last_vaild_time_)) {
                return SwitchResult::INVALID_TIME;
            }
            has_vaild_time_ = true;
            last_vaild_time_ = time_ms;
            accountPostureUsage(time_ms);

            if (target == current_posture_) {
                return SwitchResult::REJECTED_SAME_MODE;
            }
            if (has_switched_ && time_ms - last_switch_time_ < kCooldownMs) 
            {
                return SwitchResult::REJECTED_COOLDOWN;
            }

            last_switch_time_ = time_ms;
            has_switched_ = true;
            current_posture_ = target;
            return SwitchResult::ACCEPTED;
        }

        bool shouldEngageTarget(const RadarAlert& alert) const
        {
            if (alert.vulnerable_pct >=15){
                double d = distanceTo(alert.target_x, alert.target_y);
                return d < kEngageRangeM;
            }
            return false;
        }

        Posture currentPosture() const
        {
            return current_posture_;
        }

        int postureUsage(Posture posture) const
        {
            return posture_usage_ms_[postureIndex(posture)];
        }

        bool isPostureDecayed(Posture posture) const
        {
            return postureUsage(posture) > kPostureDecayMs;
        }

    private:
        int postureIndex(Posture posture) const
        {
            switch (posture)
            {
            case Posture::MOVE:
                return 0;
            case Posture::ATTACK:
                return 1;
            case Posture::DEFENSE:
                return 2;
            }
        return 0;
        }

        void accountPostureUsage(int time_ms)
        {
            if (!has_usage_time_)
            {
                has_usage_time_ = true;
                last_usage_time_ = time_ms;
                return;
            }
            if (time_ms > last_usage_time_)
            {
                posture_usage_ms_[postureIndex(current_posture_)] += 
                    time_ms - last_usage_time_;
                last_usage_time_ = time_ms;
            }
        }

        Posture current_posture_ = Posture::MOVE;
        bool has_vaild_time_ = false;
        int last_vaild_time_ = 0;
        bool has_switched_ = false;
        int last_switch_time_ = 0;
        bool has_usage_time_ = false;
        int last_usage_time_ = 0;
        int posture_usage_ms_[3] = {0, 0, 0};
};



std::string currentPosture(Posture posture)
        {
            switch (posture) {
                case Posture::MOVE:
                    return "MOVE";
                case Posture::ATTACK:
                    return "ATTACK";
                case Posture::DEFENSE:
                    return "DEFENSE";
            }
            return "UNKNOWN";
        }

        std::string switchResult(SwitchResult result)
        {
            switch (result) {
                case SwitchResult::ACCEPTED:
                    return "ACCEPTED";
                case SwitchResult::REJECTED_COOLDOWN:
                    return "REJECTED_COOLDOWN";
                case SwitchResult::REJECTED_SAME_MODE:
                    return "REJECTED_SAME_MODE";
                case SwitchResult::INVALID_TIME:
                    return "INVALID_TIME";
                }
            return "UNKNOWN";
        }


        std::string printFunction(Posture posture, bool decayed = false)
        {
            if(decayed)
            {
                switch (posture) 
                {
                    case Posture::ATTACK:
                        return "获得2 倍热量冷却增益，底盘功率上限降为原来的1/2，获得25%易伤";
                    case Posture::DEFENSE:
                        return "获得25%防御增益，底盘功率上限降为原来的1/2，热量冷却速率降为原来的1/3";
                    case Posture::MOVE:
                        return "获得1.2倍底盘功率增益，获得25%易伤，热量冷却速率降为原来的1/3";
                }
                return "UNKNOWN";
            }

            switch (posture)
            {
                case Posture::ATTACK:
                    return "获得3 倍热量冷却增益，底盘功率上限降为原来的1/2，获得25%易伤";
                case Posture::DEFENSE:
                    return "获得50%防御增益，底盘功率上限降为原来的1/2，热量冷却速率降为原来的1/3";
                case Posture::MOVE:
                    return "获得1.5 倍底盘功率增益，获得25%易伤，热量冷却速率降为原来的1/3";
            }
            return "UNKNOWN";
        }


// TODO 3: 定义子类 Radar（公有继承自 Robot）
//   - 构造时接收 std::shared_ptr<HistoryBuffer<RadarAlert>> 共享预警信道
//   - 实现 processReport(int time_ms, const std::shared_ptr<Infantry>& target,
//                        double est_x, double est_y, RadarAlert& out_alert)
//     更新目标进度 P，若目标进入易伤状态（vulnerablePercent() > 0），写入共享信道并返回 true

class Radar : public Robot
{
    public:
        Radar(int id, double x, double y,
            std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel): 
            Robot(id, x, y), alert_channel_(alert_channel)
        {
            std::cout << "[Radar " << id << "] 构造 pos=(" << x << ", " << y << "), 预警信道=" << alert_channel_.get() << "\n";
        }

        ~Radar()
        {
            std::cout << "[Radar " << id() << "] 析构\n";
        }

        bool processReport(int time_ms, const std::shared_ptr<Infantry>& target,
                    double est_x, double est_y, RadarAlert& out_alert)
        {
            target->updateRadarMark(est_x, est_y);
            target->findRadarareport(time_ms);
            out_alert.time_ms = time_ms;
            out_alert.target_id = target->id();
            out_alert.target_x = target->x();
            out_alert.target_y = target->y();
            out_alert.mark_progress = target->markProgress();
            out_alert.vulnerable_pct = target->vulnerablePercent();

            if (out_alert.vulnerable_pct > 0) {
                alert_channel_->add(out_alert);
                return true;
            }
            return false;
        };

    int applyDataTimeout(int now_ms, std::vector<std::shared_ptr<Infantry>>& targets)
    {
        int decay_count = 0;
        for (const auto& target : targets)
        {
            if (target)
            {
                decay_count += target->applyDataTimeout(now_ms);
            }
        }
        return decay_count;
    }

    private:
        std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel_;
        MarkAccuracy accuracy = MarkAccuracy::ERROR;
};

// 预设仿真事件序列（已提供，请勿修改）
inline std::vector<SimEvent> buildSimulationEvents()
{
    std::vector<SimEvent> events;

    // 1. t=0ms: 手动请求 MOVE
    events.push_back(SimEvent{0, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});

    // 2. t=200ms ~ 3000ms (5Hz, 15帧): 准确识别近处敌方 3 号步兵 (8.0, 5.0)
    for (int i = 1; i <= 15; ++i)
    {
        events.push_back(SimEvent{i * 200, EventType::RADAR_REPORT, 3, 8.2, 5.1, Posture::MOVE});
    }

    // 3. t=3200ms, 3400ms, 3600ms: 对远处敌方 4 号步兵 (15.0, 15.0) 进行 2 次半准确 + 1 次准确标记
    events.push_back(SimEvent{3200, EventType::RADAR_REPORT, 4, 16.0, 15.0, Posture::MOVE});
    events.push_back(SimEvent{3400, EventType::RADAR_REPORT, 4, 16.0, 15.0, Posture::MOVE});
    events.push_back(SimEvent{3600, EventType::RADAR_REPORT, 4, 15.2, 15.1, Posture::MOVE});

    // 4. t=4000ms, 4200ms: 对 3 号步兵上报错误坐标 (0.0, 0.0) -> 两次错误衰减
    events.push_back(SimEvent{4000, EventType::RADAR_REPORT, 3, 0.0, 0.0, Posture::MOVE});
    events.push_back(SimEvent{4200, EventType::RADAR_REPORT, 3, 0.0, 0.0, Posture::MOVE});

    // 5. t=5000ms / 7800ms: 手动请求 DEFENSE
    events.push_back(SimEvent{5000, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::DEFENSE});
    events.push_back(SimEvent{7800, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::DEFENSE});

    // 6. t=7200ms / -500ms: 时间倒退与负时间
    events.push_back(SimEvent{7200, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});
    events.push_back(SimEvent{-500, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::ATTACK});

    // 7. t=12800ms: 手动请求 MOVE
    events.push_back(SimEvent{12800, EventType::MANUAL_POSTURE, 0, 0.0, 0.0, Posture::MOVE});

    return events;
}

}  // namespace RM2027


void runBonusSimulation()
{
    std::cout << "\n--- Bonus 模式仿真 ---\n";

    std::unique_ptr<RM2027::Sentry> sentry_ptr =
        std::make_unique<RM2027::Sentry>(7, 5.0, 5.0);
    std::unique_ptr<RM2027::Sentry> sentry = std::move(sentry_ptr);
    std::cout << "哨兵 unique_ptr 转移后原指针是否为 nullptr: "
              << (sentry_ptr == nullptr ? "是" : "否") << '\n';

    std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel =
        std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
    std::cout << "alert_channel.use_count() 初始 = " << alert_channel.use_count() << '\n';

    std::unique_ptr<RM2027::Radar> radar =
        std::make_unique<RM2027::Radar>(9, 0.0, 0.0, alert_channel);
    std::cout << "alert_channel.use_count() 雷达持有后 = "
              << alert_channel.use_count() << '\n';

    std::vector<std::shared_ptr<RM2027::Infantry>> infantry_list;
    infantry_list.push_back(std::make_shared<RM2027::Infantry>(3, 8.0, 5.0));
    infantry_list.push_back(std::make_shared<RM2027::Infantry>(4, 15.0, 15.0));

    int timeout_count = 0;
    int last_event_time_ms = 0;

    for (const auto& ev : RM2027::buildSimulationEvents())
    {
        if (ev.time_ms > last_event_time_ms)
        {
            last_event_time_ms = ev.time_ms;
        }

        timeout_count += radar->applyDataTimeout(ev.time_ms, infantry_list);

        if (ev.type == RM2027::EventType::RADAR_REPORT)
        {
            auto target_it = std::find_if(
                infantry_list.begin(), infantry_list.end(),
                [&ev](const std::shared_ptr<RM2027::Infantry>& inf)
                { return inf->id() == ev.target_id; });

            if (target_it != infantry_list.end())
            {
                RM2027::RadarAlert alert{};

                if (radar->processReport(ev.time_ms, *target_it, ev.x, ev.y, alert) &&
                    sentry->shouldEngageTarget(alert))
                {
                    sentry->switchPosture(ev.time_ms, RM2027::Posture::ATTACK);
                }
            }
        }
        else if (ev.type == RM2027::EventType::MANUAL_POSTURE)
        {
            sentry->switchPosture(ev.time_ms, ev.posture);
        }
    }

    std::cout << "\n--- Bonus 1: 雷达数据中断自动衰减 ---\n";
    std::cout << "事件循环中自动触发的超时 ERROR 判定次数: " << timeout_count << '\n';
    for (const auto& enemy : infantry_list)
    {
        std::cout << "Infantry " << enemy->id()
                  << " 超时衰减后 P=" << enemy->markProgress()
                  << " vulnerable=" << enemy->vulnerablePercent() << "%\n";
    }

    std::cout << "\n--- Bonus 2: 哨兵姿态累计使用时间衰减 ---\n";
    const int bonus_end_time_ms =
        last_event_time_ms + RM2027::Sentry::kPostureDecayMs;
    std::cout << "为触发 180s 阈值，哨兵 " << sentry->id()
              << " 从 " << last_event_time_ms << "ms 继续推进到 "
              << bonus_end_time_ms << "ms\n";
    sentry->switchPosture(bonus_end_time_ms, sentry->currentPosture());

    auto print_posture_usage = [&sentry](RM2027::Posture posture)
    {
        const int usage_ms = sentry->postureUsage(posture);
        const bool decayed = sentry->isPostureDecayed(posture);
        std::cout << "Sentry " << sentry->id() << " "
                  << RM2027::currentPosture(posture)
                  << " 累计=" << usage_ms << "ms, 是否衰减="
                  << (decayed ? "yes" : "no")
                  << ", 效果: " << RM2027::printFunction(posture, decayed)
                  << '\n';
    };

    print_posture_usage(RM2027::Posture::MOVE);
    print_posture_usage(RM2027::Posture::ATTACK);
    print_posture_usage(RM2027::Posture::DEFENSE);

    std::cout << "\n--- 释放观察 ---\n";
    std::cout << "alert_channel.use_count() before reset = "
              << alert_channel.use_count() << '\n';

    radar.reset();
    std::cout << "after radar.reset() = " << alert_channel.use_count() << '\n';

    alert_channel.reset();
    std::cout << "after alert_channel.reset() = " << alert_channel.use_count() << '\n';
}


int main()
{
    std::cout << std::fixed << std::setprecision(1);

    // TODO 4: 初始化赛场对象（严禁裸 new/delete）：
    //   1) 用 std::unique_ptr 创建 7 号哨兵 (5.0, 5.0)，用 std::move 转移所有权并检查原指针为 nullptr
    //   2) 创建共享预警信道 std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel，
    //      用 std::unique_ptr 创建 9 号雷达 (0.0, 0.0, alert_channel)，打印 alert_channel.use_count() (1 -> 2)
    //   3) 用 std::vector<std::shared_ptr<RM2027::Infantry>> 管理敌方 3 号 (8.0, 5.0) 和 4 号 (15.0, 15.0) 步兵
    //   4) 创建切换日志缓冲区 RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log
    
    std::unique_ptr<RM2027::Sentry> sentry_ptr = std::make_unique<RM2027::Sentry>(7, 5.0, 5.0);
    std::unique_ptr<RM2027::Sentry> sentry = std::move(sentry_ptr); 
    std::cout << "哨兵原指针是否为空: " << (sentry_ptr == nullptr ? "是" : "否") << "\n";
  
    std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel = 
        std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
    std::cout << "初始信道: " << alert_channel.use_count() << "\n";

    std::unique_ptr<RM2027::Radar> radar_ptr = 
        std::make_unique<RM2027::Radar>(9, 0.0, 0.0, alert_channel);
    std::cout << "雷达持有后: " << alert_channel.use_count() << "\n";

    std::vector<std::shared_ptr<RM2027::Infantry>> infantry_list;
    infantry_list.push_back(std::make_shared<RM2027::Infantry>(3, 8.0, 5.0));
    infantry_list.push_back(std::make_shared<RM2027::Infantry>(4, 15.0, 15.0));

    RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log;     

    // TODO 5: 使用 for (const auto& ev : RM2027::buildSimulationEvents()) 驱动事件循环：
    //   - RADAR_REPORT: 查找目标步兵 -> 调用 radar->processReport(...) -> 若产生预警且 sentry->shouldEngageTarget(alert) 为真，
    //                   自动触发哨兵切 ATTACK 并记入 switch_log（source="RADAR_AUTO"）
    //   - MANUAL_POSTURE: 执行手动姿态切换并记入 switch_log（source="MANUAL"）

    for (const auto& ev : RM2027::buildSimulationEvents())
    {
        if (ev.type == RM2027::EventType::RADAR_REPORT)
        {
            auto target_it = std::find_if(infantry_list.begin(), infantry_list.end(),
                [&ev](const std::shared_ptr<RM2027::Infantry>& inf) { return inf->id() == ev.target_id; });

            if (target_it != infantry_list.end())
            {
                RM2027::RadarAlert alert{};

                if (radar_ptr->processReport(ev.time_ms, *target_it,
                    ev.x, ev.y, alert) && sentry->shouldEngageTarget(alert))
                {
                    RM2027::SwitchResult result =
                        sentry->switchPosture(ev.time_ms, RM2027::Posture::ATTACK);

                    switch_log.add(RM2027::SwitchRecord{
                        ev.time_ms, RM2027::Posture::ATTACK, result,
                        sentry->currentPosture(), "RADAR_AUTO"});
                } 
            } 
        } else if (ev.type == RM2027::EventType::MANUAL_POSTURE) {
                RM2027::SwitchResult result = sentry->switchPosture(ev.time_ms, ev.posture);
                switch_log.add(RM2027::SwitchRecord{
                    ev.time_ms, ev.posture, result,
                    sentry->currentPosture(), "MANUAL"});
        }
    }

    // TODO 6: Lambda 日志回放与最终汇总：
    //   - 编写按值捕获哨兵编号的打印 Lambda（ACCEPTED 时打印默认效果摘要）
    //   - 编写按引用捕获 4 个计数器的统计 Lambda，遍历 switch_log.items() 回放并统计
    //   - 输出切换统计汇总、雷达累计预警条数、两台敌方步兵最终 P 与易伤
    //   - 依次调用 radar.reset() 和 alert_channel.reset()，观察 alert_channel.use_count() (2 -> 1 -> 0)
    const int sentry_id = sentry->id();

    auto print_record = [sentry_id](const RM2027::SwitchRecord& record)
    {
        std::cout << "[Sentry" << sentry_id <<"] t= "<< record.time_ms << "ms"
                  << " source=" << record.source << " request=" << RM2027::currentPosture(record.requested)
                  << " result=" << RM2027::switchResult(record.result)
                  << " current=" << RM2027::currentPosture(record.current_after);

        if (record.result == RM2027::SwitchResult::ACCEPTED) {
            std::cout << " | "
                      << RM2027::printFunction(record.current_after);
        }
        std::cout << '\n';
    };

    int accepted_count = 0;
    int cooldown_count = 0;
    int same_mode_count = 0;
    int invalid_time_count = 0;

    auto count_record =
        [&accepted_count, &cooldown_count,&same_mode_count, &invalid_time_count]
        (const RM2027::SwitchRecord& record) 
    {
        switch (record.result) 
        {
            case RM2027::SwitchResult::ACCEPTED:
                ++accepted_count;
                break;
            case RM2027::SwitchResult::REJECTED_COOLDOWN:
                ++cooldown_count;
                break;
            case RM2027::SwitchResult::REJECTED_SAME_MODE:
                ++same_mode_count;
                break;
            case RM2027::SwitchResult::INVALID_TIME:
                ++invalid_time_count;
                break;
        }
    };

    std::cout << "\n--- 哨兵姿态切换记录 --\n";
    for (const auto& record : switch_log.items())
    {
        print_record(record);
        count_record(record);
    }

    std::cout << "\n--- 日志表格 ---\n";
    std::cout << "| 序号 | 时间 (ms) | 触发来源 | 请求姿态 | 预期结果 | 处理后姿态 | 说明 |";
    std::cout << "|---:|---:|---|---|---|---|---|\n";

    int last_accepted_time = -1;
    bool has_accepted_record = false;
    int row_index = 0;

    for (const auto& record : switch_log.items())
    {
        ++row_index;
        std::ostringstream note;
        note << std::fixed << std::setprecision(1);

        if (record.source == "RADAR_AUTO")
        {
            const RM2027::RadarAlert* matched_alert = nullptr;
            for (const auto& alert : alert_channel->items())
            {
                if (alert.time_ms == record.time_ms)
                {
                    matched_alert = &alert;
                    break;
                }
            }

            if (matched_alert != nullptr)
            {
                note << matched_alert->target_id << " 号步兵 P="
                     << matched_alert->mark_progress << "（"
                     << matched_alert->vulnerable_pct << "% 易伤）且距哨兵 "
                     << sentry->distanceTo(matched_alert->target_x,
                                           matched_alert->target_y)
                     << "m < 6.0m";
            }
            else
            {
                note << "雷达预警触发自动切换";
            }

            if (record.result == RM2027::SwitchResult::ACCEPTED)
            {
                note << (has_accepted_record ? "，切换成功" : "，首次切换成功");
            }
            else if (record.result == RM2027::SwitchResult::REJECTED_SAME_MODE)
            {
                note << "，哨兵已在 "
                     << RM2027::currentPosture(record.current_after);
            }
            else if (record.result == RM2027::SwitchResult::REJECTED_COOLDOWN)
            {
                note << "，冷却中";
            }
            else
            {
                note << "，时间非法";
            }
        }
        else
        {
            switch (record.result)
            {
            case RM2027::SwitchResult::REJECTED_SAME_MODE:
                if (row_index == 1)
                {
                    note << "初始即为 "
                         << RM2027::currentPosture(record.current_after);
                }
                else
                {
                    note << "当前已处于 "
                         << RM2027::currentPosture(record.current_after);
                }
                break;
            case RM2027::SwitchResult::REJECTED_COOLDOWN:
                note << "距 " << last_accepted_time << "ms 不足 5000ms";
                break;
            case RM2027::SwitchResult::ACCEPTED:
                if (has_accepted_record)
                {
                    const int elapsed = record.time_ms - last_accepted_time;
                    note << "距 " << last_accepted_time << "ms ";
                    if (elapsed == RM2027::Sentry::kCooldownMs)
                    {
                        note << "恰好 5000ms，切换成功";
                    }
                    else
                    {
                        note << "满足冷却，切换成功";
                    }
                }
                else
                {
                    note << "首次切换成功";
                }
                break;
            case RM2027::SwitchResult::INVALID_TIME:
                if (record.time_ms < 0)
                {
                    note << "时间为负，不改变任何状态";
                }
                else
                {
                    note << "时间倒退，不改变任何状态";
                }
                break;
            }
        }

        std::cout << "| " << row_index << " | `" << record.time_ms
                  << "` | `" << record.source
                  << "` | `" << RM2027::currentPosture(record.requested)
                  << "` | `" << RM2027::switchResult(record.result)
                  << "` | `" << RM2027::currentPosture(record.current_after)
                  << "` | " << note.str() << " |\n";

        if (record.result == RM2027::SwitchResult::ACCEPTED)
        {
            last_accepted_time = record.time_ms;
            has_accepted_record = true;
        }
    }


    std::cout << "\n--- 统计汇总 ---\n";
    std::cout << "ACCEPTED: " << accepted_count << '\n'
              << "REJECTED_COOLDOWN: " << cooldown_count << '\n'
              << "REJECTED_SAME_MODE: " << same_mode_count << '\n'
              << "INVALID_TIME: " << invalid_time_count << '\n';

    std::cout << "雷达预警: " << alert_channel->size() << '\n';

    for (const auto& enemy : infantry_list) {
        std::cout << "Infantry " << enemy->id()
                  << " P=" << enemy->markProgress()
                  << " vulnerable=" << enemy->vulnerablePercent() << "%\n";
    }

    std::cout << "alert_channel.use_count() 初始 = "
              << alert_channel.use_count() << '\n';

    radar_ptr.reset();
    std::cout << "radar.reset() 后 " << alert_channel.use_count() << '\n';

    alert_channel.reset();
    std::cout << "alert_channel.reset() 后 " << alert_channel.use_count() << '\n';

    runBonusSimulation();

    return 0;
}