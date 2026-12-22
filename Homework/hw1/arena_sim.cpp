#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include<cstdio>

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

class Infantry: public Robot
{
    public:
        explicit Infantry(int id,double x=0.0,double y=0.0): Robot(id,x,y),mark_progress_(0.0),mark_delta_(0.0),pre_sta_(MarkAccuracy::ERROR)
        {
            printf("[Infantry %d ] 构造 \n",id);
        }
        ~Infantry()
        {
            printf("[Infantry %d] 析构 \n",id());
        }
        MarkAccuracy updateRadarMark(double est_x,double est_y)
        {
            double d=distanceTo(est_x,est_y);
            MarkAccuracy cur_sta;
            if(d<0.8) cur_sta=MarkAccuracy::ACCURATE;
            else if(d<1.6) cur_sta=MarkAccuracy::SEMI_ACCURATE;
            else cur_sta=MarkAccuracy::ERROR;

            if(cur_sta==MarkAccuracy::ACCURATE)
            {
                if(pre_sta_==MarkAccuracy::ACCURATE||pre_sta_==MarkAccuracy::SEMI_ACCURATE)
                    mark_delta_+=1.0;
                else mark_delta_=1.0;
            }
            else if(cur_sta==MarkAccuracy::SEMI_ACCURATE)
            {
                if(pre_sta_==MarkAccuracy::ACCURATE||pre_sta_==MarkAccuracy::SEMI_ACCURATE)
                    mark_delta_+=0.5;
                else mark_delta_=0.5;
            }
            else if(cur_sta==MarkAccuracy::ERROR)
            {
                if(pre_sta_==MarkAccuracy::ERROR)
                    mark_delta_=mark_delta_-0.8;
                else mark_delta_=-0.8;
            }

            pre_sta_=cur_sta;
            mark_progress_+=mark_delta_;
            if(mark_progress_<0)mark_progress_=0;
            if(mark_progress_>150)mark_progress_=150;

            return cur_sta;
        }
        double markProgress() const {return mark_progress_;}
        int vulnerablePercent() const 
        {
            if(mark_progress_<100)return 0;
            else if(mark_progress_<120)return 15;
            else return 20;
        }

    private:
        double mark_progress_,mark_delta_;
        MarkAccuracy pre_sta_;
};

// TODO 2: 定义子类 Sentry（公有继承自 Robot）
//   - 常量：kCooldownMs = 5000，kEngageRangeM = 6.0
//   - 实现 SwitchResult switchPosture(int time_ms, Posture target)（5 步切换规则）
//   - 实现 bool shouldEngageTarget(const RadarAlert& alert) const（易伤 >= 15% 且距离 < 6.0m）
//   - 实现姿态/结果字符串转换及默认效果摘要辅助函数

class Sentry:public Robot
{
    public:
        static constexpr int kCooldownMs=5000;
        static constexpr double kEngageRangeM=6.0;
        explicit Sentry(int id,double x=0.0,double y=0.0):Robot(id,x,y),current_posture_(Posture::MOVE),last_switch_time_ms_(-1),last_valid_time_ms_(0)
        {
            printf("[Sentry %d ] 构造 \n",id);
        }
        ~Sentry()
        {
            printf("[Sentry %d] 析构 \n",id());
        }
        
        static std::string postureToString(Posture p)
        {
            switch (p) {
                case Posture::MOVE:    return "MOVE";
                case Posture::ATTACK:  return "ATTACK";
                case Posture::DEFENSE: return "DEFENSE";
            }
            return "UNKNOWN";
        }
        static std::string resultToString(SwitchResult r)
        {
            switch (r) {
                case SwitchResult::ACCEPTED:             return "ACCEPTED";
                case SwitchResult::REJECTED_COOLDOWN:    return "REJECTED_COOLDOWN";
                case SwitchResult::REJECTED_SAME_MODE:   return "REJECTED_SAME_MODE";
                case SwitchResult::INVALID_TIME:         return "INVALID_TIME";
            }
            return "UNKNOWN";
        }

        static void res_report(const std::string& s)
        {
            // std::string s=postureToString(current_posture_);

            if(s=="MOVE") printf("    1.5 倍底盘功率增益、25%% 易伤、热量冷却速率降为原来的 1/3\n");
            if(s=="ATTACK") printf("    3 倍热量冷却增益、底盘功率上限降为原来的 1/2、25%% 易伤\n");
            if(s=="DEFENSE") printf("    50%% 防御增益、底盘功率上限降为原来的 1/2、热量冷却速率降为原来的 1/3\n");
            
        }
        SwitchResult switchPosture(int time_ms, Posture target)
        {
            if(!(time_ms>=0&&time_ms>=last_valid_time_ms_))
            {
                return SwitchResult::INVALID_TIME;
            }
            last_valid_time_ms_=time_ms;
            if(target==current_posture_)
            return SwitchResult::REJECTED_SAME_MODE;
            if(!(last_switch_time_ms_<0||time_ms-last_switch_time_ms_>=kCooldownMs))
            return SwitchResult::REJECTED_COOLDOWN;
            
            current_posture_=target;
            last_switch_time_ms_=time_ms;

            std::string s=postureToString(current_posture_);
            printf("[switchPosture accepted,current_posture: %s]\n",s.c_str());
            res_report(s);

            return SwitchResult::ACCEPTED;
        }
        bool shouldEngageTarget(const RadarAlert& alert) const
        {
            double dx=alert.target_x;
            double dy=alert.target_y;
            return (alert.vulnerable_pct>=15&&distanceTo(dx,dy)<kEngageRangeM);
        }
        Posture currentPosture() const{return current_posture_;}

    private:
        Posture current_posture_;
        int last_switch_time_ms_,last_valid_time_ms_;
};

// TODO 3: 定义子类 Radar（公有继承自 Robot）
//   - 构造时接收 std::shared_ptr<HistoryBuffer<RadarAlert>> 共享预警信道
//   - 实现 processReport(int time_ms, const std::shared_ptr<Infantry>& target,
//                        double est_x, double est_y, RadarAlert& out_alert)
//     更新目标进度 P，若目标进入易伤状态（vulnerablePercent() > 0），写入共享信道并返回 true

class Radar:public Robot
{
    public:
    Radar(int id,double x,double y,std::shared_ptr<HistoryBuffer<RadarAlert>> alert_channel):Robot(id,x,y),alert_channel_(alert_channel)
    {
        printf("[Radar %d ] 构造 \n",id);
    }
    ~Radar()
    {
        printf("[Radar %d ] 析构 \n",id());
    }

    bool processReport(int time_ms,const std::shared_ptr<Infantry>& target,double est_x,double est_y,RadarAlert& out_alert)
    {
        target->updateRadarMark(est_x,est_y);
        int Pct=target->vulnerablePercent();
        if(Pct>0)
        {
            out_alert.time_ms=time_ms;
            out_alert.target_id=target->id();
            out_alert.target_x=target->x();
            out_alert.target_y=target->y();
            out_alert.mark_progress=target->markProgress();
            out_alert.vulnerable_pct=Pct; 
            alert_channel_->add(out_alert);
            return 1;
        }
        return 0;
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

    std::unique_ptr<RM2027::Sentry> uni_sentry=std::make_unique<RM2027::Sentry>(7,5.0,5.0);
    std::unique_ptr<RM2027::Sentry> sentry=std::move(uni_sentry);
    if(uni_sentry==nullptr)
    {
        printf("转移后,原unique_sentry为空\n");
    }

    std::shared_ptr<RM2027::HistoryBuffer<RM2027::RadarAlert>> alert_channel=std::make_shared<RM2027::HistoryBuffer<RM2027::RadarAlert>>();
    printf("owner count: %ld \n",alert_channel.use_count());
    std::unique_ptr<RM2027::Radar> radar=std::make_unique<RM2027::Radar>(9,0.0,0.0,alert_channel);
    printf("owner count: %ld \n",alert_channel.use_count());

    std::vector<std::shared_ptr<RM2027::Infantry> > enemy_infantry;
    enemy_infantry.push_back(std::make_shared<RM2027::Infantry>(3,8.0,5.0));
    enemy_infantry.push_back(std::make_shared<RM2027::Infantry>(4,15.0,15.0));

    RM2027::HistoryBuffer<RM2027::SwitchRecord> switch_log;
    // TODO 5: 使用 for (const auto& ev : RM2027::buildSimulationEvents()) 驱动事件循环：
    //   - RADAR_REPORT: 查找目标步兵 -> 调用 radar->processReport(...) -> 若产生预警且 sentry->shouldEngageTarget(alert) 为真，
    //                   自动触发哨兵切 ATTACK 并记入 switch_log（source="RADAR_AUTO"）
    //   - MANUAL_POSTURE: 执行手动姿态切换并记入 switch_log（source="MANUAL"）

    for (const auto& ev: RM2027::buildSimulationEvents())
    {
        if(ev.type==RM2027::EventType::RADAR_REPORT)
        {
            // int tar_id=ev.target_id;
            std::shared_ptr<RM2027::Infantry> tar_infan;
            for(const auto& infan:enemy_infantry)
            {
                if(infan->id()==ev.target_id){tar_infan=infan;break;}
            }
            RM2027::RadarAlert out_alert;
            if(radar->processReport(ev.time_ms,tar_infan,ev.x,ev.y,out_alert)&&sentry->shouldEngageTarget(out_alert))
            {
                RM2027::SwitchRecord cur_log;
                cur_log.time_ms=ev.time_ms; cur_log.requested=RM2027::Posture::ATTACK;
                cur_log.result=sentry->switchPosture(ev.time_ms,RM2027::Posture::ATTACK);
                cur_log.current_after=sentry->currentPosture();
                cur_log.source="RADAR_AUTO";
                switch_log.add(cur_log);
            }
        }
        else if(ev.type==RM2027::EventType::MANUAL_POSTURE)
        {
            RM2027::SwitchRecord cur_log;
            cur_log.time_ms=ev.time_ms; cur_log.requested=ev.posture;
            cur_log.result=sentry->switchPosture(ev.time_ms,ev.posture);
            cur_log.current_after=sentry->currentPosture();
            cur_log.source="MANUAL";
            switch_log.add(cur_log);
        }
    }

    // TODO 6: Lambda 日志回放与最终汇总：
    //   - 编写按值捕获哨兵编号的打印 Lambda（ACCEPTED 时打印默认效果摘要）
    //   - 编写按引用捕获 4 个计数器的统计 Lambda，遍历 switch_log.items() 回放并统计
    //   - 输出切换统计汇总、雷达累计预警条数、两台敌方步兵最终 P 与易伤
    //   - 依次调用 radar.reset() 和 alert_channel.reset()，观察 alert_channel.use_count() (2 -> 1 -> 0)
    int sentry_id=sentry->id();
    auto print_record=[sentry_id](const RM2027::SwitchRecord& rec)
    {
        printf("[t=%5d] sentry#%d source=%-11s requested=%-7s result=%-18s current=%s\n",
               rec.time_ms,sentry_id,rec.source.c_str(),
               RM2027::Sentry::postureToString(rec.requested).c_str(),
               RM2027::Sentry::resultToString(rec.result).c_str(),
               RM2027::Sentry::postureToString(rec.current_after).c_str());

        if (rec.result==RM2027::SwitchResult::ACCEPTED)
            RM2027::Sentry::res_report(RM2027::Sentry::postureToString(rec.current_after));
    };
    int cnt_accepted=0,cnt_cooldown=0,cnt_same=0,cnt_invalid=0;
    auto cnt_record=[&](const RM2027::SwitchRecord& rec)
    {
        std::string s=RM2027::Sentry::resultToString(rec.result);
        if(s=="ACCEPTED") cnt_accepted++;
        else if(s=="REJECTED_COOLDOWN") cnt_cooldown++;
        else if(s=="REJECTED_SAME_MODE") cnt_same++;
        else if(s=="INVALID_TIME") cnt_invalid++;
    };
    printf("===== switch log =====\n");
    for (const auto& rec : switch_log.items())
    {
        print_record(rec);
        cnt_record(rec);
    }
    printf("===== summary =====\n");
    printf("total=%zu  ACCEPTED=%d  REJECTED_COOLDOWN=%d  REJECTED_SAME_MODE=%d  INVALID_TIME=%d\n",
           switch_log.size(), cnt_accepted, cnt_cooldown, cnt_same, cnt_invalid);
    printf("radar alerts=%zu\n", alert_channel->size());

    for (const auto& inf : enemy_infantry)
        printf("Infantry %d: P=%.1f  vulnerable=%d%%\n",
               inf->id(), inf->markProgress(), inf->vulnerablePercent());

    printf("alert_channel owner_count=%ld\n", alert_channel.use_count());
    radar.reset();
    printf("after radar.reset(): owner_count=%ld\n", alert_channel.use_count());
    alert_channel.reset();
    printf("after alert_channel.reset(): owner_count=0\n");
    return 0;
}
