// ============================================================================
//  estimator.h — kf_iu 目标状态估计: 延迟带输入不确定度 Kalman 跟踪器 +
//    两帧 ±3σ 截断确认与 dt 无关 v_res 机动协方差复位 + 单帧反向惊讶门 +
//    一阶差分在线噪声地板 R_est。由采集线程逐帧驱动 (estimator_step),
//    估计结果经 TargetState 发布给控制拍 (DEFAULT_FREQ) tick; 每帧返回实测
//    dt (标定采样复用)。
// ============================================================================

#pragma once

#include <chrono>
#include <cstdint>

#include "core/control.h"

// CV Kalman 稳态协方差不动点 (保证静态阶跃零初值噪声踢脚)
void kfiu_steady_P(double R, double dt, double out_P[3]);

// 滤波器跨帧状态 (采集线程持有, 每帧经 estimator_step 推进)
struct EstimatorState {
    bool filt_init = false;
    double e[2] = {0.0, 0.0};
    double v[2] = {0.0, 0.0};
    double P[2][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}; // {p00, p01, p11}
    double R_est[2] = {0.0, 0.0};
    double d_ema[2] = {0.0, 0.0};
    double nu_c_prev[2] = {0.0, 0.0};
    bool have_prev[2] = {false, false};
    double ff_sur[2] = {1.0, 1.0};
    double z_prev[2] = {0.0, 0.0};
    double z_meas_prev[2] = {0.0, 0.0};
    double v_res_prev[2] = {0.0, 0.0};
    double last_bl[2] = {0.0, 0.0};
    uint32_t int_clear_seq[2] = {0, 0};
    bool have_frame_prev = false;
    std::chrono::steady_clock::time_point t_frame_prev = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point t_prev = std::chrono::steady_clock::now();
};

// 推进一帧: 延迟带输入不确定度 Kalman 更新与 g_target 发布; 返回本帧实测 dt (ms,
//   钳制到 1–100)。found/best_dx/best_dy 为本帧目标筛选结果; box_w/box_h 是同一
//   检测框的宽/高 (px), 随目标一起发布 (控制拍按 smooth% 导开火期瞄准框);
//   自身运动换算取本帧一次快照的账本来源与逐轴比例 (io/pad_output.h 的
//   own_motion_ledger/own_motion_scale/own_motion_is_pad)。
float estimator_step(EstimatorState& st, std::chrono::steady_clock::time_point now,
                     bool found, float best_dx, float best_dy,
                     float box_w, float box_h, float l_est, float max_v,
                     int cam_fps = 120);
