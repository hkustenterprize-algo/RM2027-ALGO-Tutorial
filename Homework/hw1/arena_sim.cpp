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
    Infantry(int id, double x, double y) : Robot(id, x, y)
    {
        std::cout << "[Infantry " << id << "] 构造\n";
    }
    ~Infantry() { std::cout << "[Infantry " << id() << "] 析构\n"; }

    MarkAccuracy updateRadarMark(double est_x, double est_y)
    {
        double d = distanceTo(est_x, est_y);
        MarkAccuracy acc;
        if (d < 0.8)
            acc = MarkAccuracy::ACCURATE;
        else if (d < 1.6)
            acc = MarkAccuracy::SEMI_ACCURATE;
        else
            acc = MarkAccuracy::ERROR;

        bool last_ok = last_ != MarkAccuracy::ERROR;
        if (acc == MarkAccuracy::ERROR)
        {
            mark_delta_ = last_ok ? -0.8 : mark_delta_ - 0.8;
        }
        else
        {
            double add = (acc == MarkAccuracy::ACCURATE) ? 1.0 : 0.5;
            mark_delta_ = last_ok ? mark_delta_ + add : add;
        }

        mark_progress_ = std::clamp(mark_progress_ + mark_delta_, 0.0, 150.0);
        last_ = acc;
        return acc;
    }

    double markProgress() const { return mark_progress_; }

    int vulnerablePercent() const
    {
        if (mark_progress_ >= 120) return 20;
        if (mark_progress_ >= 100) return 15;
        return 0;
    }

private:
    double mark_progress_ = 0.0;
    double mark_delta_ = 0.0;
    MarkAccuracy last_ = MarkAccuracy::ERROR;  // 一开始x=0, 当ERROR结果一样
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

    Sentry(int id, double x, double y) : Robot(id, x, y)
    {
        std::cout << "[Sentry " << id << "] 构造\n";
    }
    ~Sentry() { std::cout << "[Sentry " << id() << "] 析构\n"; }

    SwitchResult switchPosture(int time_ms, Posture target)
    {
        if (time_ms < 0 || time_ms < last_valid_time_ms_)
            return SwitchResult::INVALID_TIME;
        last_valid_time_ms_ = time_ms;

        if (target == current_posture_)
            return SwitchResult::REJECTED_SAME_MODE;

        if (switched_ && time_ms - last_switch_time_ms_ < kCooldownMs)
            return SwitchResult::REJECTED_COOLDOWN;

        current_posture_ = target;
        last_switch_time_ms_ = time_ms;
        switched_ = true;
        return SwitchResult::ACCEPTED;
    }

    bool shouldEngageTarget(const RadarAlert& alert) const
    {
        return alert.vulnerable_pct >= 15 && distanceTo(alert.target_x, alert.target_y) < kEngageRangeM;
    }

    Posture currentPosture() const { return current_posture_; }

    static std::string postureStr(Posture p)
    {
        if (p == Posture::ATTACK) return "ATTACK";
        if (p == Posture::DEFENSE) return "DEFENSE";
        return "MOVE";
    }

    static std::string resultStr(SwitchResult r)
    {
        switch (r)
        {
            case SwitchResult::ACCEPTED: return "ACCEPTED";
            case SwitchResult::REJECTED_COOLDOWN: return "REJECTED_COOLDOWN";
            case SwitchResult::REJECTED_SAME_MODE: return "REJECTED_SAME_MODE";
            default: return "INVALID_TIME";
        }
    }

    static std::string effect(Posture p)
    {
        if (p == Posture::ATTACK) return "3倍热量冷却, 底盘功率上限1/2, 25%易伤";
        if (p == Posture::DEFENSE) return "50%防御, 底盘功率上限1/2, 热量冷却1/3";
        return "1.5倍底盘功率, 25%易伤, 热量冷却1/3";
    }

private:
    Posture current_posture_ = Posture::MOVE;
    int last_valid_time_ms_ = 0;
    int last_switch_time_ms_ = 0;
    bool switched_ = false;
};

// TODO 3: 定义子类 Radar（公有继承自 Robot）
//   - 构造时接收 std::shared_ptr<HistoryBuffer<RadarAlert>> 共享预警信道
//   - 实现 processReport(int time_ms, const std::shared_ptr<Infantry>& target,
//                        double est_x, double est_y, RadarAlert& out_alert)
//     更新目标进度 P，若目标进入易伤状态（vulnerablePercent() > 0），写入共享信道并返回 true
class Radar : public Robot
{
public:
    Radar(int id, double x, double y, std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel)
        : Robot(id, x, y), alert_channel_(alert_channel)
    {
        std::cout << "[Radar " << id << "] 构造\n";
    }
    ~Radar() { std::cout << "[Radar " << id() << "] 析构\n"; }

    bool processReport(int time_ms, const std::shared_ptr<Infantry>& target, double est_x, double est_y,
                       RadarAlert& out_alert)
    {
        target->updateRadarMark(est_x, est_y);
        int pct = target->vulnerablePercent();
        if (pct == 0) return false;

        // 用真实位置, 不用est
        out_alert = RadarAlert{time_ms, target->id(), target->x(), target->y(), target->markProgress(), pct};
        alert_channel_->add(out_alert);
        return true;
    }

private:
    std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel_;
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

int main()
{
    std::cout << std::fixed << std::setprecision(1);

    // TODO 4: 初始化赛场对象（严禁裸 new/delete）：
    //   1) 用 std::unique_ptr 创建 7 号哨兵 (5.0, 5.0)，用 std::move 转移所有权并检查原指针为 nullptr
    //   2) 创建共享预警信道 std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel，
    //      用 std::unique_ptr 创建 9 号雷达 (0.0, 0.0, alert_channel)，打印 alert_channel.use_count() (1 -> 2)
    //   3) 用 std::vector<std::shared_ptr<RM2027::Infantry>> 管理敌方 3 号 (8.0, 5.0) 和 4 号 (15.0, 15.0) 步兵
    //   4) 创建切换日志缓冲区 RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log
    auto tmp = std::make_unique<RM2027::Sentry>(7, 5.0, 5.0);
    std::unique_ptr<RM2027::Sentry> sentry = std::move(tmp);
    if (tmp == nullptr) std::cout << "move之后原指针是nullptr\n";

    auto alert_channel = std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
    std::cout << "alert_channel use_count = " << alert_channel.use_count() << "\n";
    auto radar = std::make_unique<RM2027::Radar>(9, 0.0, 0.0, alert_channel);
    std::cout << "创建radar后 use_count = " << alert_channel.use_count() << "\n";

    std::vector<std::shared_ptr<RM2027::Infantry>> enemies;
    enemies.push_back(std::make_shared<RM2027::Infantry>(3, 8.0, 5.0));
    enemies.push_back(std::make_shared<RM2027::Infantry>(4, 15.0, 15.0));

    RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log;

    // TODO 5: 使用 for (const auto& ev : RM2027::buildSimulationEvents()) 驱动事件循环：
    //   - RADAR_REPORT: 查找目标步兵 -> 调用 radar->processReport(...) -> 若产生预警且 sentry->shouldEngageTarget(alert) 为真，
    //                   自动触发哨兵切 ATTACK 并记入 switch_log（source="RADAR_AUTO"）
    //   - MANUAL_POSTURE: 执行手动姿态切换并记入 switch_log（source="MANUAL"）
    for (const auto& ev : RM2027::buildSimulationEvents())
    {
        if (ev.type == RM2027::EventType::MANUAL_POSTURE)
        {
            auto res = sentry->switchPosture(ev.time_ms, ev.posture);
            switch_log.add({ev.time_ms, ev.posture, res, sentry->currentPosture(), "MANUAL"});
            continue;
        }

        for (auto& e : enemies)
        {
            if (e->id() != ev.target_id) continue;
            RM2027::RadarAlert alert;
            if (radar->processReport(ev.time_ms, e, ev.x, ev.y, alert) && sentry->shouldEngageTarget(alert))
            {
                auto res = sentry->switchPosture(ev.time_ms, RM2027::Posture::ATTACK);
                switch_log.add({ev.time_ms, RM2027::Posture::ATTACK, res, sentry->currentPosture(), "RADAR_AUTO"});
            }
            break;
        }
    }

    // TODO 6: Lambda 日志回放与最终汇总：
    //   - 编写按值捕获哨兵编号的打印 Lambda（ACCEPTED 时打印默认效果摘要）
    //   - 编写按引用捕获 4 个计数器的统计 Lambda，遍历 switch_log.items() 回放并统计
    //   - 输出切换统计汇总、雷达累计预警条数、两台敌方步兵最终 P 与易伤
    //   - 依次调用 radar.reset() 和 alert_channel.reset()，观察 alert_channel.use_count() (2 -> 1 -> 0)
    int sid = sentry->id();
    auto print = [sid](const RM2027::SwitchRecord& r)
    {
        std::cout << "[哨兵" << sid << "] t=" << r.time_ms << "ms " << r.source << " 请求"
                  << RM2027::Sentry::postureStr(r.requested) << " -> " << RM2027::Sentry::resultStr(r.result)
                  << ", 当前" << RM2027::Sentry::postureStr(r.current_after) << "\n";
        if (r.result == RM2027::SwitchResult::ACCEPTED)
            std::cout << "    效果: " << RM2027::Sentry::effect(r.current_after) << "\n";
    };

    int ok = 0, cooldown = 0, same = 0, invalid = 0;
    auto count = [&ok, &cooldown, &same, &invalid](const RM2027::SwitchRecord& r)
    {
        if (r.result == RM2027::SwitchResult::ACCEPTED) ok++;
        else if (r.result == RM2027::SwitchResult::REJECTED_COOLDOWN) cooldown++;
        else if (r.result == RM2027::SwitchResult::REJECTED_SAME_MODE) same++;
        else invalid++;
    };

    std::cout << "\n---- 切换记录 ----\n";
    for (const auto& r : switch_log.items())
    {
        print(r);
        count(r);
    }

    std::cout << "\n---- 统计 ----\n";
    std::cout << "一共" << switch_log.size() << "条\n";
    std::cout << "ACCEPTED: " << ok << "\n";
    std::cout << "REJECTED_COOLDOWN: " << cooldown << "\n";
    std::cout << "REJECTED_SAME_MODE: " << same << "\n";
    std::cout << "INVALID_TIME: " << invalid << "\n";
    std::cout << "雷达预警: " << alert_channel->size() << "条\n";
    for (const auto& e : enemies)
        std::cout << "Infantry " << e->id() << ": P=" << e->markProgress() << " 易伤" << e->vulnerablePercent() << "%\n";

    std::cout << "\nuse_count = " << alert_channel.use_count() << "\n";
    radar.reset();
    std::cout << "radar.reset() 后 " << alert_channel.use_count() << "\n";
    alert_channel.reset();
    std::cout << "alert_channel.reset() 后 " << alert_channel.use_count() << "\n\n";

    return 0;
}
