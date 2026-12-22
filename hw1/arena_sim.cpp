#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <map>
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
        ACCURATE,      // d < 0.8m
        SEMI_ACCURATE, // 0.8m <= d < 1.6m
        ERROR          // d >= 1.6m
    };

    // 仿真事件类型（已提供）
    enum class EventType
    {
        RADAR_REPORT,  // 雷达上报敌方步兵坐标
        MANUAL_POSTURE // 指挥手下发哨兵姿态切换请求
    };

    // 雷达发给哨兵的预警消息（已提供）
    struct RadarAlert
    {
        int time_ms;
        int target_id;
        double target_x;
        double target_y;
        double mark_progress;
        int vulnerable_pct; // 0 / 15 / 20
    };

    // 哨兵姿态切换日志记录（已提供）
    struct SwitchRecord
    {
        int time_ms;
        Posture requested;
        SwitchResult result;
        Posture current_after;
        std::string source; // "MANUAL" / "RADAR_AUTO"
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
        void add(const T &item) { data_.push_back(item); }
        std::size_t size() const { return data_.size(); }
        const std::vector<T> &items() const { return data_; }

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
        Infantry(int _id, double x, double y) : Robot(_id, x, y)
        {
            std::cout << "[系统] 敌方步兵" << _id << "号创建成功" << std::endl;
        }
        ~Infantry()
        {
            std::cout << "[系统] 敌方步兵" << id() << "号销毁成功" << std::endl;
        }
        int updateRadarTimer(int time_ms, bool reporting)
        {
            int missed = 0;
            if (last_report_ms >= 0)
            {
                const int elapsed = time_ms - last_report_ms;
                int due = elapsed / kTimeoutMs;
                if (reporting && elapsed % kTimeoutMs == 0)
                    --due;

                while (decay_count < due)
                {
                    applyMark(MarkAccuracy::ERROR);
                    ++decay_count;
                    ++missed;
                }
            }
            if (reporting)
            {
                last_report_ms = time_ms;
                decay_count = 0;
            }
            return missed;
        }

        MarkAccuracy updateRadarMark(double x, double y)
        {
            double d = distanceTo(x, y);
            MarkAccuracy c_acc;
            if (d < 0.8)
                c_acc = MarkAccuracy::ACCURATE;
            else if (d >= 0.8 && d < 1.6)
                c_acc = MarkAccuracy::SEMI_ACCURATE;
            else
                c_acc = MarkAccuracy::ERROR;
            applyMark(c_acc);
            return c_acc;
        }
        double markDelta() const { return mark_delta_; }
        double markProgress() const { return mark_progress_; }
        int vulnerablePercent() const
        {
            int a;
            if (mark_progress_ < 100)
                a = 0;
            else if (mark_progress_ >= 100 && mark_progress_ < 120)
                a = 15;
            else
                a = 20;
            return a;
        }

    private:
        void applyMark(MarkAccuracy c_acc)
        {
            if (c_acc == MarkAccuracy::ACCURATE)
            {
                if (l_acc == MarkAccuracy::ACCURATE || l_acc == MarkAccuracy::SEMI_ACCURATE)
                    mark_delta_++;
                else
                    mark_delta_ = 1;
            }
            else if (c_acc == MarkAccuracy::SEMI_ACCURATE)
            {
                if (l_acc == MarkAccuracy::ERROR)
                    mark_delta_ = 0.5;
                else
                    mark_delta_ += 0.5;
            }
            else
            {
                if (l_acc == MarkAccuracy::ERROR)
                    mark_delta_ -= 0.8;
                else
                    mark_delta_ = -0.8;
            }

            l_acc = c_acc;
            mark_progress_ = std::clamp(mark_progress_ + mark_delta_, 0.0, 150.0);
        }

        static constexpr int kTimeoutMs = 500;
        int last_report_ms = -1;
        int decay_count = 0;
        double mark_progress_ = 0.0;
        double mark_delta_ = 0.0;
        MarkAccuracy l_acc = MarkAccuracy::ERROR;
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
        Sentry(int _id, double x, double y) : Robot(_id, x, y)
        {
            std::cout << "[系统] 我方哨兵" << _id << "号创建成功" << std::endl;
        }
        ~Sentry()
        {
            std::cout << "[系统] 我方哨兵" << id() << "号销毁成功" << std::endl;
        }
        SwitchResult switchPosture(int time_ms, Posture target)
        {
            if (time_ms < 0 || time_ms < l_valid_time_ms)
                return SwitchResult::INVALID_TIME;
            l_valid_time_ms = time_ms;
            if (target == c_posture)
                return SwitchResult::REJECTED_SAME_MODE;
            if (l_switch_time_ms != -1 && (time_ms - l_switch_time_ms) < kCooldownMs)
                return SwitchResult::REJECTED_COOLDOWN;
            c_posture = target;
            l_switch_time_ms = time_ms;
            return SwitchResult::ACCEPTED;
        }
        bool shouldEngageTarget(const RadarAlert &alert) const
        {
            double d = distanceTo(alert.target_x, alert.target_y);
            if (alert.vulnerable_pct >= 15 && d < kEngageRangeM)
                return true;
            return false;
        }
        Posture currentPosture() const { return c_posture; }
        static std::string posture2string(Posture p)
        {
            switch (p)
            {
            case Posture::MOVE:
                return "MOVE";
            case Posture::ATTACK:
                return "ATTACK";
            case Posture::DEFENSE:
                return "DEFENSE";
            default:
                return "GUNMU";
            }
        }
        static std::string result2string(SwitchResult s)
        {
            switch (s)
            {
            case SwitchResult::ACCEPTED:
                return "ACCEPTED";
            case SwitchResult::INVALID_TIME:
                return "INVALID_TIME";
            case SwitchResult::REJECTED_COOLDOWN:
                return "REJECTED_COOLDOWN";
            case SwitchResult::REJECTED_SAME_MODE:
                return "REJECTED_SAME_MODE";
            default:
                return "GUNMU";
            }
        }
        static std::string postureEffect(Posture p)
        {
            switch (p)
            {
            case Posture::MOVE:
                return "1.5 倍底盘功率增益、25% 易伤、热量冷却速率降为原来的 1/3";
            case Posture::ATTACK:
                return "3 倍热量冷却增益、底盘功率上限降为原来的 1/2、25% 易伤";
            case Posture::DEFENSE:
                return "50% 防御增益、底盘功率上限降为原来的 1/2、热量冷却速率降为原来的 1/3";
            default:
                return "GUNMU";
            }
        }

    private:
        int l_switch_time_ms = -1;
        int l_valid_time_ms = -1;
        Posture c_posture = Posture::MOVE;
    };

    // TODO 3: 定义子类 Radar（公有继承自 Robot）
    //   - 构造时接收 std::shared_ptr<HistoryBuffer<RadarAlert>> 共享预警信道
    //   - 实现 processReport(int time_ms, const std::shared_ptr<Infantry>& target,
    //                        double est_x, double est_y, RadarAlert& out_alert)
    //     更新目标进度 P，若目标进入易伤状态（vulnerablePercent() > 0），写入共享信道并返回 true
    class Radar : public Robot
    {
    public:
        Radar(int id, double x, double y, std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel) : Robot(id, x, y), alert_channel_(alert_channel)
        {
            std::cout << "[系统] 我方雷达" << id << "号创建成功" << std::endl;
        }
        ~Radar()
        {
            std::cout << "[系统] 我方雷达" << id() << "号销毁成功" << std::endl;
        }
        bool processReport(int time_ms, const std::shared_ptr<Infantry> &target, double est_x, double est_y, RadarAlert &out_alert)
        {
            target->updateRadarMark(est_x, est_y);
            int vulner_percent = target->vulnerablePercent();
            if (vulner_percent == 0)
                return false;
            out_alert.time_ms = time_ms;
            out_alert.target_id = target->id();
            out_alert.target_x = target->x();
            out_alert.target_y = target->y();
            out_alert.mark_progress = target->markProgress();
            out_alert.vulnerable_pct = target->vulnerablePercent();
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

    void demoPostureDecay()
    {
        std::cout << "\nBonus 2 | 每种姿态先使用 100 秒，切回后再用 80 秒和 1 毫秒\n";
        Sentry demo(8, 5.0, 5.0);
        const auto order = {Posture::ATTACK, Posture::DEFENSE, Posture::MOVE};
        const std::map<Posture, std::string> reduced = {
            {Posture::ATTACK, "2 倍热量冷却增益、底盘功率上限降为原来的 1/2、25% 易伤"},
            {Posture::DEFENSE, "25% 防御增益、底盘功率上限降为原来的 1/2、热量冷却速率降为原来的 1/3"},
            {Posture::MOVE, "1.2 倍底盘功率增益、25% 易伤、热量冷却速率降为原来的 1/3"}};
        std::map<Posture, int> used_ms;
        int now_ms = 0;
        auto stay = [&](int duration_ms)
        {
            now_ms += duration_ms;
            used_ms[demo.currentPosture()] += duration_ms;
        };

        for (Posture p : order)
        {
            demo.switchPosture(now_ms, p);
            stay(100000);
        }

        for (Posture p : order)
        {
            demo.switchPosture(now_ms, p);
            const Posture current = demo.currentPosture();
            for (int elapsed_ms : {80000, 1})
            {
                stay(elapsed_ms);
                const int total = used_ms[current];
                const auto effect = total > 180000 ? reduced.at(current) : Sentry::postureEffect(current);
                std::cout << Sentry::posture2string(current) << " 累计 " << total << " ms | " << effect << '\n';
            }
        }
    }

} // namespace RM2027

int main(int argc, char *argv[])
{
    const bool bonus = argc == 2 && std::string(argv[1]) == "--bonus";
    if (argc > 1 && !bonus)
    {
        std::cerr << "用法：arena_sim [--bonus]\n";
        return 1;
    }
    std::cout << std::fixed << std::setprecision(1);

    // TODO 4: 初始化赛场对象（严禁裸 new/delete）：
    //   1) 用 std::unique_ptr 创建 7 号哨兵 (5.0, 5.0)，用 std::move 转移所有权并检查原指针为 nullptr
    //   2) 创建共享预警信道 std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel，
    //      用 std::unique_ptr 创建 9 号雷达 (0.0, 0.0, alert_channel)，打印 alert_channel.use_count() (1 -> 2)
    //   3) 用 std::vector<std::shared_ptr<RM2027::Infantry>> 管理敌方 3 号 (8.0, 5.0) 和 4 号 (15.0, 15.0) 步兵
    //   4) 创建切换日志缓冲区 RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log
    auto sentry7 = std::make_unique<RM2027::Sentry>(7, 5.0, 5.0);
    auto sentry = std::move(sentry7);
    if (sentry7 == nullptr)
        std::cout << "所有权转移成功" << std::endl;
    else
        std::cout << "所有权转移失败" << std::endl;
    auto alert_channel = std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
    auto radar9 = std::make_unique<RM2027::Radar>(9, 0.0, 0.0, alert_channel);

    std::vector<std::shared_ptr<RM2027::Infantry>> enemies;
    enemies.push_back(std::make_shared<RM2027::Infantry>(3, 8.0, 5.0));
    enemies.push_back(std::make_shared<RM2027::Infantry>(4, 15.0, 15.0));

    RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log;

    // TODO 5: 使用 for (const auto& ev : RM2027::buildSimulationEvents()) 驱动事件循环：
    //   - RADAR_REPORT: 查找目标步兵 -> 调用 radar->processReport(...) -> 若产生预警且 sentry->shouldEngageTarget(alert) 为真，
    //                   自动触发哨兵切 ATTACK 并记入 switch_log（source="RADAR_AUTO"）
    //   - MANUAL_POSTURE: 执行手动姿态切换并记入 switch_log（source="MANUAL"）
    if (bonus)
        std::cout << "\nBonus 1 | 每台步兵每失联 500 ms 记一次 ERROR\n";
    for (const RM2027::SimEvent &ev : RM2027::buildSimulationEvents())
    {
        if (bonus)
        {
            for (const auto &enemy : enemies)
            {
                const bool reporting = ev.type == RM2027::EventType::RADAR_REPORT
                                       && ev.target_id == enemy->id();
                const int missed = enemy->updateRadarTimer(ev.time_ms, reporting);
                if (missed > 0)
                    std::cout << "截至 " << ev.time_ms << " ms | 步兵 " << enemy->id()
                              << " | 补计 " << missed << " 次 ERROR | x = " << enemy->markDelta()
                              << " | P = " << enemy->markProgress() << '\n';
            }
        }

        RM2027::SwitchRecord record{};
        if (ev.type == RM2027::EventType::MANUAL_POSTURE)
        {
            record.requested = ev.posture;
            record.source = "MANUAL";
        }
        else if (ev.type == RM2027::EventType::RADAR_REPORT)
        {
            RM2027::RadarAlert alert{};
            bool has_alert = false;
            for (const auto &enemy : enemies)
            {
                if (enemy->id() == ev.target_id)
                {
                    has_alert = radar9->processReport(ev.time_ms, enemy, ev.x, ev.y, alert);
                    break;
                }
            }
            if (!has_alert || !sentry->shouldEngageTarget(alert))
                continue;

            record.requested = RM2027::Posture::ATTACK;
            record.source = "RADAR_AUTO";
        }
        else
        {
            continue;
        }

        record.time_ms = ev.time_ms;
        record.result = sentry->switchPosture(ev.time_ms, record.requested);
        record.current_after = sentry->currentPosture();
        switch_log.add(record);
    }

    // TODO 6: Lambda 日志回放与最终汇总：
    //   - 编写按值捕获哨兵编号的打印 Lambda（ACCEPTED 时打印默认效果摘要）
    //   - 编写按引用捕获 4 个计数器的统计 Lambda，遍历 switch_log.items() 回放并统计
    //   - 输出切换统计汇总、雷达累计预警条数、两台敌方步兵最终 P 与易伤
    //   - 依次调用 radar.reset() 和 alert_channel.reset()，观察 alert_channel.use_count() (2 -> 1 -> 0)
    const int sentry_id = sentry->id();
    const auto print_record = [sentry_id](const RM2027::SwitchRecord &record)
    {
        std::cout << "[哨兵 " << sentry_id << "] " << record.time_ms << " ms"
                  << " | " << record.source
                  << " | 请求 " << RM2027::Sentry::posture2string(record.requested)
                  << " | " << RM2027::Sentry::result2string(record.result)
                  << " | 当前 " << RM2027::Sentry::posture2string(record.current_after) << '\n';
        if (record.result == RM2027::SwitchResult::ACCEPTED)
            std::cout << "  姿态效果 " << RM2027::Sentry::postureEffect(record.current_after) << '\n';
    };

    int accepted = 0;
    int cooldown = 0;
    int same_mode = 0;
    int invalid_time = 0;
    const auto count_record = [&accepted, &cooldown, &same_mode, &invalid_time](const RM2027::SwitchRecord &record)
    {
        switch (record.result)
        {
        case RM2027::SwitchResult::ACCEPTED:
            accepted++;
            break;
        case RM2027::SwitchResult::REJECTED_COOLDOWN:
            cooldown++;
            break;
        case RM2027::SwitchResult::REJECTED_SAME_MODE:
            same_mode++;
            break;
        case RM2027::SwitchResult::INVALID_TIME:
            invalid_time++;
            break;
        }
    };

    std::cout << "\n哨兵姿态切换回放\n";
    for (const auto &record : switch_log.items())
    {
        print_record(record);
        count_record(record);
    }

    std::cout << "\n切换统计\n"
              << "ACCEPTED: " << accepted << '\n'
              << "REJECTED_COOLDOWN: " << cooldown << '\n'
              << "REJECTED_SAME_MODE: " << same_mode << '\n'
              << "INVALID_TIME: " << invalid_time << '\n';
    std::cout << "\n雷达累计预警 " << alert_channel->size() << " 条\n";
    for (const auto &alert : alert_channel->items())
    {
        std::cout << "时间: " << alert.time_ms << " ms"
                  << " | 目标: " << alert.target_id
                  << " | P = " << alert.mark_progress
                  << " | 易伤: " << alert.vulnerable_pct << "%\n";
    }
    if (bonus)
    {
        for (const auto &enemy : enemies)
            std::cout << "步兵 " << enemy->id() << " | 最终 P = " << enemy->markProgress()
                      << " | 易伤 " << enemy->vulnerablePercent() << "%\n";
        RM2027::demoPostureDecay();
    }
    std::cout << "\n";
    return 0;
}
