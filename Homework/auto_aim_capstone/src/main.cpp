#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/highgui.hpp>
#include <string>
#include <vector>

#include "auto_aim_capstone/auto_aim_pipeline.hpp"
#include "auto_aim_capstone/simulator.hpp"

namespace fs = std::filesystem;

namespace {

struct ScenarioCriteria {
    double min_hit_rate;
    int min_hits;
    double max_pos_rmse;
    double max_vyaw_rmse;
    double weight;
};

ScenarioCriteria getCriteria(rm_capstone::ScenarioId id) {
    switch (id) {
        case rm_capstone::ScenarioId::PATROL:
            return {0.75, 20, 0.15, 0.60, 0.25};
        case rm_capstone::ScenarioId::SPIN_SLOW:
            return {0.60, 15, 0.18, 0.80, 0.25};
        case rm_capstone::ScenarioId::SPIN_FAST_MOVE:
            return {0.50, 12, 0.20, 1.20, 0.25};
        case rm_capstone::ScenarioId::COMPOSITE:
            return {0.45, 12, 0.22, 1.80, 0.25};
    }
    return {0.50, 10, 0.20, 1.50, 0.25};
}

rm_capstone::ScenarioMetrics runScenario(const rm_capstone::SimConfig &cfg,
                                         rm_capstone::ScenarioId scenario_id,
                                         const std::string &mode,
                                         bool enable_gui,
                                         const fs::path &output_dir) {
    rm_capstone::ClosedLoopSimulator sim(cfg, scenario_id, 2027 + static_cast<uint32_t>(scenario_id));
    rm_capstone::AutoAimPipeline pipeline(cfg);

    const fs::path log_path = output_dir / ("sim_log_" + sim.scenarioName() + ".csv");
    std::ofstream csv(log_path);
    csv << "t,gt_cx,gt_cy,gt_cz,gt_vx,gt_vy,gt_yaw,gt_vyaw,"
        << "est_valid,est_cx,est_cy,est_cz,est_vx,est_vy,est_yaw,est_vyaw,"
        << "gimbal_yaw,gimbal_pitch,cmd_yaw,cmd_pitch,fire,det_count,shots,hits,occluded\n";

    int total_frames = 0;
    int visible_frames = 0;
    int detected_frames = 0;

    double pos_sq_err_sum = 0.0;
    double vyaw_sq_err_sum = 0.0;
    int ekf_eval_count = 0;

    double aim_err_deg_sum = 0.0;
    int aim_eval_count = 0;

    const int num_frames = static_cast<int>(std::round(sim.duration() * cfg.vision_fps));
    for (int f = 0; f < num_frames; ++f) {
        auto frame = sim.captureFrame();
        ++total_frames;
        if (!frame.occluded) ++visible_frames;

        std::vector<rm_capstone::ArmorDetection> detections;
        std::vector<rm_capstone::ArmorObsWorld> world_obs;
        rm_capstone::AimCommand cmd;

        if (mode == "tracker_only") {
            cmd = pipeline.processWorldObservations(frame.noisy_world_obs, frame.gimbal);
            if (!frame.noisy_world_obs.empty()) ++detected_frames;
        } else {
            cmd = pipeline.processFrame(frame.image_bgr, frame.gimbal, &detections, &world_obs);
            if (!detections.empty()) ++detected_frames;
        }

        const auto &est = pipeline.currentEstimate();
        const auto &gt = frame.ground_truth;

        // 跳过前 1.5s 预热阶段与遮挡段后统计 EKF 误差
        if (frame.timestamp >= 1.5 && !frame.occluded && est.valid) {
            Eigen::Vector3d dp = est.x.head<3>() - gt.x.head<3>();
            pos_sq_err_sum += dp.squaredNorm();
            double dvy = est.x(7) - gt.x(7);
            vyaw_sq_err_sum += dvy * dvy;
            ++ekf_eval_count;
        }

        if (cmd.valid_target && cmd.fire) {
            double dy = rm_capstone::normalizeAngle(cmd.target_yaw - frame.gimbal.yaw);
            double dp = cmd.target_pitch - frame.gimbal.pitch;
            aim_err_deg_sum += std::hypot(dy, dp) * 180.0 / M_PI;
            ++aim_eval_count;
        }

        csv << std::fixed << std::setprecision(5)
            << frame.timestamp << ","
            << gt.x(0) << "," << gt.x(1) << "," << gt.x(2) << ","
            << gt.x(3) << "," << gt.x(4) << "," << gt.x(6) << "," << gt.x(7) << ","
            << (est.valid ? 1 : 0) << ","
            << est.x(0) << "," << est.x(1) << "," << est.x(2) << ","
            << est.x(3) << "," << est.x(4) << "," << est.x(6) << "," << est.x(7) << ","
            << frame.gimbal.yaw << "," << frame.gimbal.pitch << ","
            << cmd.target_yaw << "," << cmd.target_pitch << ","
            << (cmd.fire ? 1 : 0) << ","
            << (mode == "tracker_only" ? frame.noisy_world_obs.size() : detections.size()) << ","
            << sim.shotsFired() << "," << sim.hits() << ","
            << (frame.occluded ? 1 : 0) << "\n";

        if (enable_gui) {
            cv::Mat hud = sim.renderHud(frame, detections, est, cmd);
            cv::imshow("RM2027 Auto-Aim Capstone Simulator", hud);
            int key = cv::waitKey(1);
            if (key == 27 || key == 'q') break;
        }

        sim.step(cmd);
    }

    rm_capstone::ScenarioMetrics m;
    m.scenario_name = sim.scenarioName();
    m.total_frames = total_frames;
    m.visible_frames = visible_frames;
    m.detected_frames = detected_frames;
    m.shots_fired = sim.shotsFired();
    m.hits = sim.hits();
    m.hit_rate = (m.shots_fired > 0) ? (static_cast<double>(m.hits) / m.shots_fired) : 0.0;
    m.detection_rate = (m.visible_frames > 0) ? (static_cast<double>(m.detected_frames) / m.visible_frames) : 0.0;
    m.ekf_pos_rmse_m = (ekf_eval_count > 0) ? std::sqrt(pos_sq_err_sum / ekf_eval_count) : 99.0;
    m.ekf_vyaw_rmse_rps = (ekf_eval_count > 0) ? std::sqrt(vyaw_sq_err_sum / ekf_eval_count) : 99.0;
    m.mean_aim_error_deg = (aim_eval_count > 0) ? (aim_err_deg_sum / aim_eval_count) : 99.0;

    auto c = getCriteria(scenario_id);
    // 单场景百分制评分：命中率 50% + 有效命中数 20% + EKF 位置精度 15% + EKF 角速度精度 15%
    double s_hit_rate = std::clamp(m.hit_rate / std::max(0.01, c.min_hit_rate), 0.0, 1.15);
    double s_hits = std::clamp(static_cast<double>(m.hits) / std::max(1, c.min_hits), 0.0, 1.10);
    double s_pos = std::clamp(1.0 - std::max(0.0, m.ekf_pos_rmse_m - 0.03) / (c.max_pos_rmse * 1.5), 0.0, 1.0);
    double s_vyaw = std::clamp(1.0 - std::max(0.0, m.ekf_vyaw_rmse_rps - 0.15) / (c.max_vyaw_rmse * 1.5), 0.0, 1.0);
    m.score = std::clamp(50.0 * std::min(1.0, s_hit_rate) + 20.0 * std::min(1.0, s_hits) +
                             15.0 * s_pos + 15.0 * s_vyaw,
                         0.0, 100.0);

    m.passed = (m.hit_rate >= c.min_hit_rate) &&
               (m.hits >= c.min_hits) &&
               (m.ekf_pos_rmse_m <= c.max_pos_rmse) &&
               (m.ekf_vyaw_rmse_rps <= c.max_vyaw_rmse);

    return m;
}

void writeReportJson(const fs::path &json_path,
                     const std::string &mode,
                     const std::vector<rm_capstone::ScenarioMetrics> &results,
                     double total_score) {
    std::ofstream ofs(json_path);
    ofs << "{\n";
    ofs << "  \"mode\": \"" << mode << "\",\n";
    ofs << "  \"total_score\": " << std::fixed << std::setprecision(2) << total_score << ",\n";
    ofs << "  \"scenarios\": [\n";
    for (size_t i = 0; i < results.size(); ++i) {
        const auto &r = results[i];
        ofs << "    {\n"
            << "      \"name\": \"" << r.scenario_name << "\",\n"
            << "      \"shots\": " << r.shots_fired << ",\n"
            << "      \"hits\": " << r.hits << ",\n"
            << "      \"hit_rate\": " << std::setprecision(4) << r.hit_rate << ",\n"
            << "      \"detection_rate\": " << std::setprecision(4) << r.detection_rate << ",\n"
            << "      \"ekf_pos_rmse_m\": " << std::setprecision(4) << r.ekf_pos_rmse_m << ",\n"
            << "      \"ekf_vyaw_rmse_rps\": " << std::setprecision(4) << r.ekf_vyaw_rmse_rps << ",\n"
            << "      \"mean_aim_error_deg\": " << std::setprecision(4) << r.mean_aim_error_deg << ",\n"
            << "      \"score\": " << std::setprecision(2) << r.score << ",\n"
            << "      \"passed\": " << (r.passed ? "true" : "false") << "\n"
            << "    }" << (i + 1 < results.size() ? "," : "") << "\n";
    }
    ofs << "  ]\n";
    ofs << "}\n";
}

}  // namespace

int main(int argc, char **argv) {
    std::string scenario_arg = "all";
    std::string mode = "full";
    std::string config_path = "config/sim_config.yaml";
    std::string output_dir_str = "output";
    bool enable_gui = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--scenario" && i + 1 < argc) {
            scenario_arg = argv[++i];
        } else if (arg == "--mode" && i + 1 < argc) {
            mode = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--output" && i + 1 < argc) {
            output_dir_str = argv[++i];
        } else if (arg == "--gui") {
            enable_gui = true;
        } else if (arg == "--headless") {
            enable_gui = false;
        } else if (arg == "-h" || arg == "--help") {
            std::cout << "Usage: " << argv[0]
                      << " [--scenario 1|2|3|4|all] [--mode full|tracker_only]"
                      << " [--config config/sim_config.yaml] [--output output] [--headless|--gui]\n";
            return 0;
        }
    }

    if (enable_gui && std::getenv("DISPLAY") == nullptr) {
        std::cerr << "[WARN] DISPLAY 未设置，自动回退至 --headless 模式。\n";
        enable_gui = false;
    }

    rm_capstone::SimConfig cfg = rm_capstone::SimConfig::loadFromYaml(config_path);
    fs::path output_dir(output_dir_str);
    fs::create_directories(output_dir);

    std::vector<rm_capstone::ScenarioId> scenarios;
    if (scenario_arg == "all") {
        scenarios = {rm_capstone::ScenarioId::PATROL,
                     rm_capstone::ScenarioId::SPIN_SLOW,
                     rm_capstone::ScenarioId::SPIN_FAST_MOVE,
                     rm_capstone::ScenarioId::COMPOSITE};
    } else if (scenario_arg == "1" || scenario_arg == "patrol") {
        scenarios = {rm_capstone::ScenarioId::PATROL};
    } else if (scenario_arg == "2" || scenario_arg == "spin_slow") {
        scenarios = {rm_capstone::ScenarioId::SPIN_SLOW};
    } else if (scenario_arg == "3" || scenario_arg == "spin_fast_move") {
        scenarios = {rm_capstone::ScenarioId::SPIN_FAST_MOVE};
    } else if (scenario_arg == "4" || scenario_arg == "composite") {
        scenarios = {rm_capstone::ScenarioId::COMPOSITE};
    } else {
        std::cerr << "Unknown scenario: " << scenario_arg << "\n";
        return 1;
    }

    std::vector<rm_capstone::ScenarioMetrics> results;
    double weighted_sum = 0.0;
    double weight_total = 0.0;

    std::cout << "=====================================================================================\n";
    std::cout << "  RM2027 Auto-Aim Capstone Closed-Loop Evaluation  (mode=" << mode << ")\n";
    std::cout << "=====================================================================================\n";
    std::cout << std::left << std::setw(16) << "Scenario"
              << std::right << std::setw(8) << "Shots"
              << std::setw(7) << "Hits"
              << std::setw(10) << "HitRate"
              << std::setw(10) << "DetRate"
              << std::setw(11) << "PosRMSE"
              << std::setw(12) << "VyawRMSE"
              << std::setw(9) << "Score"
              << std::setw(9) << "Status" << "\n";
    std::cout << "-------------------------------------------------------------------------------------\n";

    for (auto sid : scenarios) {
        auto m = runScenario(cfg, sid, mode, enable_gui, output_dir);
        auto c = getCriteria(sid);
        weighted_sum += m.score * c.weight;
        weight_total += c.weight;
        results.push_back(m);

        std::cout << std::left << std::setw(16) << m.scenario_name
                  << std::right << std::setw(8) << m.shots_fired
                  << std::setw(7) << m.hits
                  << std::setw(9) << std::fixed << std::setprecision(1) << (m.hit_rate * 100.0) << "%"
                  << std::setw(9) << std::setprecision(1) << (m.detection_rate * 100.0) << "%"
                  << std::setw(10) << std::setprecision(3) << m.ekf_pos_rmse_m << "m"
                  << std::setw(11) << std::setprecision(2) << m.ekf_vyaw_rmse_rps << "r/s"
                  << std::setw(9) << std::setprecision(1) << m.score
                  << std::setw(9) << (m.passed ? "PASS" : "FAIL") << "\n";
    }

    double total_score = (weight_total > 0.0) ? (weighted_sum / weight_total) : 0.0;
    std::cout << "-------------------------------------------------------------------------------------\n";
    std::cout << "Overall Score: " << std::fixed << std::setprecision(2) << total_score << " / 100.00\n";
    std::cout << "Logs & Report: " << output_dir.string() << "/\n";
    std::cout << "=====================================================================================\n";

    writeReportJson(output_dir / "eval_report.json", mode, results, total_score);
    return 0;
}
