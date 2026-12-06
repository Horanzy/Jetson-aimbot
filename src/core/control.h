// ============================================================================
//  control.h — kf_iu 控制律与跟踪器的常数区 (结构参数, 编译期; 律内无手调增益 —
//    人手输入只有 core/state.h 的速度刻度与标定出来的延迟):
//    延迟带输入不确定度 Kalman 跟踪器 + 弹道-Smith 极点配置 PI + type-2
//    速度前馈。收敛带宽 wn 由标定延迟 L 自动导出 (wn=(90°−PM)π/180/L)。
//    各常量的推导与调整指引见 AGENTS.md 与 arena/laws/kf_iu.py。
// ============================================================================

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

// ========================= 跟踪器与延迟带输入不确定度 (kf_iu) =========================
constexpr float KFIU_DT0           = 1000.0f / 120.0f; // 标称帧间隔 (120fps 基准, ms)
constexpr float TRACK_JUMP_GATE    = 100.0f;           // 创新超此值 → 重置滤波器 (px)
constexpr float TARGET_STALE_MS    = 200.0f;           // 目标超时 → 暂停自瞄 (ms)
constexpr float KFIU_CTRL_FRAME_MARGIN = 0.50f;        // 控制/Smith 预测侧物理半帧余量 (L_ctrl = L + 0.5·frame_dt, 对齐帧边界采样不确定度)
constexpr float KFIU_BAND_FRAC     = 0.60f;            // 标定延迟先验半宽 ±60%·L̂ (覆盖 L20–80 宽延迟带)
constexpr float KFIU_U_SCALE       = 0.50f;            // 输入不确定度方差系数 0.5·B_L² (双端点半幅方差)
constexpr int   KFIU_SCAN_STEPS    = 12;               // 带内位移扫描网格分辨率 (13 抽头, 步长 0.1·L̂)
constexpr float KFIU_Q_V           = 2.0e-4f;          // 基线平滑加速度过程噪声 std (px/ms²)
constexpr float KFIU_NIS_THR       = 9.0f;             // 统计常数: 1 自由度 3σ 卡方门限 (3² = 9)
constexpr float KFIU_SUR_SIGMA     = 2.0f;             // 统计常数: 单帧反向惊讶门限 (2σ)
constexpr float KFIU_NOISE_STD     = 0.50f;            // 标称测量噪声先验 (px/轴)
constexpr float KFIU_R_EMA_TAU     = 150.0f;           // 在线一阶差分噪声 EMA 时间常数 (ms)
constexpr float KFIU_R_DEAD_MULT   = 4.0f;             // 在线 R 死区倍率 (2·noise_std)² / noise_std²
constexpr float KFIU_R_MAX         = 25.0f;            // 在线 R_est 上界 (px², σ ≤ 5 px)
constexpr double KFIU_SQRT_4_OVER_PI = 1.1283791670955126; // √(4/π) = E[|N(0, 2σ²)|] / σ

// ========================= 控制律: 弹道-Smith 极点配置 PI + type-2 前馈 =========================
//  带宽由标定延迟 L 导出 (免手调); 远场全速弹道逼近, 边界层平滑过渡至临界阻尼 PI;
//  前馈补跟踪速度并受间隙衰减与单帧反向惊讶门控。详见 arena/laws/kf_iu.py 与 AGENTS.md。
constexpr float KFIU_PM_DEG        = 50.0f;            // 相位裕度设计选择 (°): wn=(90°−PM)π/180/L
constexpr float KFIU_ZETA          = 1.0f;             // 临界阻尼比 (Kp = 2ζ·wn, Ki = wn²)
constexpr float KFIU_BRAKE_FACTOR  = 1.0f;             // 物理制动距离 = Vmax·L̂
constexpr float KFIU_BOUND_FRAC    = 0.20f;            // 弹道↔收敛边界层比例 (0.20·brake_dist)
constexpr float KFIU_I_GATE        = 8.0f;             // 积分距离门标尺 (px)

// ========================= 开火期瞄准框 (软死区) =========================
// 后坐力在屏幕上是每发一个阶跃 (瞄准点被推下 K px, 间隔 T)。点瞄准把每一发当
//   独立阶跃去收敛, 指令是一串 pull 脉冲 (每发压一下再等下一发 — 非人力输出)。
//   开火期 (扳机按下) 把瞄准目标从一点换成检测框内的一个"躯干窗": 误差按
//      e' = e - (1-c)·h·tanh(e/h)
//   整形 — 箱内增益 c (中心回拉趋势, 永不摆烂), 箱外增益 → 1 (大误差/拉枪/失配
//   完全不受影响: 锁的远场原样)。框的尺寸就是操作员的调节量 (热参/CLI smooth,
//   竖直死区高度占检测框高度的百分比, 横向宽 = 它的一半):
//      hy = smooth·bbox_h/200,   hx = smooth·bbox_w/400
//   smooth=0 → h=0 → e'=e (关闭)。箱内中心增益 c 固定为 BOX_CENTER_GAIN —
//   它是"锁"的语义 (箱内半增益回拉), 不是手感旋钮。
//   实测 (arena/laws/ff_pi_acc.py + arena/laws/_wip_burst.py 的后坐阶梯工况,
//   120fps L=50, bbox 100×220px, smooth=25 → hy=27.5px):
//     400rpm/K20: rmse 9.13→7.45px, e_pp 25→22px, jerk 0.029→0.017
//     600rpm/K12: rmse 3.15→3.15px, jerk 0.022→0.013
//     900rpm/K8 : rmse 2.21→2.43px, jerk 0.017→0.010 (低后座档的容差代价)
//   失配/丢帧: L30 的 rmse 8.41→4.17 (最大改善); L70/丢帧各 +8%/+3% (击发前
//   误差同步变小), s±30%/60fps/横移不升;
//   开火中 80px 阶跃: 首次到达 172→188ms、settle 302→432ms (末端 (1-c)h 以 c
//   增益缓收 — 框的语义), 过冲 3.2→4.12px (仍在箱内)。常开会拖累标准四组
//   (OVERALL 123.62→149.95), 故只门控在开火期。
const float BOX_CENTER_GAIN = 0.5f;  // 箱内中心回拉增益 (箱外恒 1: 大误差/拉枪原样;
                                     //   实测膝点 — 0.3 更平滑但开火中拉枪的 settle
                                     //   多 100ms, 0.15 会让误差骑到箱沿上)
inline float smooth_axis(float e, float h, float c) {
    if (h <= 0.0f || c >= 1.0f) return e;
    return e - (1.0f - c) * h * std::tanh(e / h);
}
// 框的半宽/半高 (px): smooth 是竖直死区高度占检测框高的百分比, 横向宽取它的一半
//   (同一百分比口径), 中心 = 瞄准点。smooth=0 → 0 (恒等)。
inline float smooth_half_h(int pct, float bbox_h) {
    return (float)pct * bbox_h / 200.0f;
}
inline float smooth_half_w(int pct, float bbox_w) {
    return (float)pct * bbox_w / 400.0f;
}

// ========================= 追踪超前 (bullet lead) =========================
// 子弹有飞行时间: 目标横移时瞄准点应沿运动方向前移, 否则弹着点在目标身后 (准星在
//   身上却打不中)。前移量 = lead% × 检测框尺寸, 方向取自目标的**绝对**屏速 ——
//   TargetState.vx/vy 是估计器扣掉自身在途位移后的目标速度, 不是准星相对运动
//   (子弹不会因为准星向右移动就向右拐弯)。饱和速度 0.25 px/ms = 本库行为模型的
//   横移带 0.12–0.4 px/ms 的中点: 典型横移拿满 lead%, 慢目标按比例给, 静止目标 0
//   (零附近连续, 没有符号抖振)。两轴都生效; 偏移在 law_tick 里**最后一步**夹框:
//   先正常算瞄准点的绝对位置, 越出 YOLO 检测框就钉在框边 —— 永远不越框。
//   落地符号: 误差输入取 e_ref = e_target + lead (律对 e_ref 归零 → 准星在目标
//   **前方** lead px, 与运动同向; 取减号会变成拖后)。
const float LEAD_V_SAT = 0.25f;   // px/ms (横移带中点)
inline float lead_offset_px(int pct, float bbox_dim, float v_abs) {
    if (pct <= 0 || bbox_dim <= 0.0f) return 0.0f;
    return (float)pct * 0.01f * bbox_dim
           * std::clamp(v_abs / LEAD_V_SAT, -1.0f, 1.0f);
}
// 逐轴超前 (最后一步): 先按公式正常算, 再把瞄准点的**绝对位置**夹进 YOLO 框
//   [0, bbox_dim], 越界就钉在框边 —— 返回相对瞄准点的偏移。aim_frac 是瞄准点在
//   框内的比例 (横向 0.5, 纵向 y_off%)。永远不把瞄准点推出检测框。
inline float lead_clamped_axis_px(int pct, float bbox_dim, float v_abs,
                                  float aim_frac) {
    const float aim = aim_frac * bbox_dim;
    const float pos = std::clamp(aim + lead_offset_px(pct, bbox_dim, v_abs),
                                 0.0f, bbox_dim);
    return pos - aim;
}

// ========================= 触发键位 (HID 按钮位掩码) =========================
const uint16_t LEFT_KEY  = 0x01;
const uint16_t RIGHT_KEY = 0x02;
const uint16_t SIDE_KEY  = 0x10;                     // 侧键2: 抑制自瞄
const uint16_t SIDE_KEY2 = 0x08;                     // 侧键1
const uint16_t BOTH_SIDE_KEYS = SIDE_KEY | SIDE_KEY2; // 双侧键: 标定触发

const int KEEP_ALIVE_MS = 200;                       // 松开触发键后保持自瞄的时间

// 单拍指令的硬上限 (counts, hid 落点): 120 counts/拍 @1kHz = 120 px/ms (hid 基线
//   1 px/count), 而出厂速度帽 -x 2000 px/s 只有 2.0 px/ms —— 它是帽的 60 倍, 故这不是
//   控制带而是失控保护: 只有积分器飞掉才撞得到, 撞到也只是让单份报告不成一次瞬移。
//   取 120 = 便于读的整百值 (选择规则); 它不参与"追不追得上"的约束 (那是 -x 的活)。
const int CMD_COUNT_CLAMP = 120;

// 跨拍控制状态 (支持单测/模式复位)
struct ControlState {
    std::chrono::steady_clock::time_point last_press{};
    float rem_x = 0.0f, rem_y = 0.0f;
    float int_x = 0.0f, int_y = 0.0f;
    uint32_t seen_clear_seq[2] = {0, 0};
    bool initialized = false;
    void reset() {
        last_press = std::chrono::steady_clock::time_point{};
        rem_x = rem_y = 0.0f;
        int_x = int_y = 0.0f;
        seen_clear_seq[0] = seen_clear_seq[1] = 0;
        initialized = false;
    }
};

extern ControlState g_control_state;
void control_reset();

// 控制拍 (周期 TICK_MS): 把自瞄指令 (counts) 与标定激励序列合成进 HID 报文的
//  位移字节; 纯透传 (-a n / 热参 aim=0) 时不注入。cam_fps 用于预测半帧余量与
//  丢帧期前馈衰减的时间尺度, rpt 为 HID_REPORT_LEN 字节报文缓冲 (只改写位移字节)。
void control_apply(int cam_fps, uint8_t* rpt, int16_t real_x, int16_t real_y,
                   std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());

// pad 输出模式的律入口 (与 control_apply 同一份律数学, 逐句一致; 指标去向不同:
//  hid 量化成 counts 写报文位移字节, pad 交付期望速度 px/ms 由合并层换算成摇杆
//  偏转)。btns 为触发键位字 (fire→LEFT_KEY, ads→RIGHT_KEY, 由 pad 侧 RT/LT 门控
//  生成 — 侧键抑制与双侧键标定是 hid 键位语义, pad 键位字恒无那些位, 分支自然
//  惰性)。速度帽逐轴取 min(热参 x, 该轴有效满偏屏速 A_eff/1000): 注入打到该轴
//  满偏即该轴行程上限 (hid 两轴同为热参 x, 算式与单帽逐位相同)。返回注入门
//  (接管开 × 触发保持窗内)。
bool control_apply_pad(int cam_fps, uint16_t btns, float& out_vx, float& out_vy,
                       std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
