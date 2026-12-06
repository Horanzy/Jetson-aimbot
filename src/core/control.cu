// ============================================================================
//  control.cu — kf_iu 的控制拍执行 (拍率 = DEFAULT_FREQ):
//    Smith 预测 ê (L_ctrl = L + 0.5·frame_dt) → 追踪超前 (--lead) →
//    FOV 边界与开火期瞄准框软死区 (--smooth) → 弹道逼近 / 边界平滑过渡 /
//    极点配置 PI (非对称充电门) + 单帧惊讶门与间隙衰减 type-2 速度前馈;
//    双侧键触发的标定状态机 (io/calib_run.h) 也在此驱动。
//    律只写一次 (law_tick), hid 与手柄通道 (pad/p5g/rp) 共用同一份数学 —
//    差别只在指标去向: hid 量化成 counts 写报文位移字节并记 g_counts/g_cmd_hist,
//    手柄通道交付期望速度 (px/ms) 并跳过 hid 专属尾巴。
// ============================================================================

#include "core/control.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "core/state.h"
#include "io/calib_run.h"
#include "io/pad_output.h"

ControlState g_control_state;

void control_reset() {
    g_control_state.reset();
}

namespace {

struct LawIn {
    int cam_fps = 120;
    int16_t real_x = 0, real_y = 0;      // 真实鼠标本拍累计位移 (hid 透传合入)
    uint16_t btns = 0;                   // 触发键位字 (fire→LEFT_KEY, ads→RIGHT_KEY)
    bool pad = false;
    uint8_t* rpt = nullptr;              // hid: HID_REPORT_LEN 字节报文 (只改写位移)
    std::chrono::steady_clock::time_point now{};
};

struct LawOut {
    float vx = 0.0f, vy = 0.0f;          // pad: 期望屏幕速度 (px/ms)
    bool gate = false;                   // pad: 注入门 (接管开 × 触发保持窗内)
};

struct CalFrame { bool active = false; int32_t cx = 0, cy = 0; };

CalFrame hid_cal_tick(int cam_fps, uint16_t btns, std::chrono::steady_clock::time_point now) {
    const CalStep st = cal_step(CAL_MODE_HID, btns, cam_fps, now);
    CalFrame c; c.active = st.active; c.cx = st.cx; c.cy = st.cy;
    return c;
}

void law_tick(const LawIn& in, LawOut& out) {
    ControlState& st = g_control_state;
    const auto now = in.now;
    if (!st.initialized) {
        st.last_press = now - std::chrono::hours(1);
        st.initialized = true;
    }

    const bool left  = (in.btns & LEFT_KEY) != 0;
    const bool right = (in.btns & RIGHT_KEY) != 0;
    const bool side  = (in.btns & SIDE_KEY) != 0;
    g_left_down.store(left);

    const bool ads = right;
    g_ads_down.store(ads);
    const LedgerPxScale sc = own_motion_scale();

    CalFrame cal;
    if (!in.pad) cal = hid_cal_tick(in.cam_fps, in.btns, now);

    int32_t fx = in.real_x, fy = in.real_y;
    double cmd_dx_px = (double)in.real_x * (double)sc.x;
    double cmd_dy_px = (double)in.real_y * (double)sc.y;

    if (!g_aim_enabled.load()) {
        st.rem_x = st.rem_y = 0.0f;
        st.int_x = st.int_y = 0.0f;
    } else if (cal.active) {
        fx = cal.cx;
        fy = cal.cy;
        cmd_dx_px = (double)cal.cx * (double)sc.x;
        cmd_dy_px = (double)cal.cy * (double)sc.y;
        st.rem_x = st.rem_y = 0.0f;
        st.int_x = st.int_y = 0.0f;
    } else {
        const int aim_mode = g_aim_mode.load();
        const bool trig = (aim_mode == 2) ? (left || right) : (aim_mode == 1) ? right : left;
        if (trig && !side) st.last_press = now;
        const bool aiming = std::chrono::duration_cast<std::chrono::milliseconds>(
                                now - st.last_press).count() <= KEEP_ALIVE_MS;
        if (in.pad) out.gate = aiming;

        if (aiming) {
            float px, py, vx, vy, le;
            float ff_sur[2];
            uint32_t clear_seq[2];
            int8_t clear_sign[2];
            bool valid;
            std::chrono::steady_clock::time_point tp;
            float bw, bh;
            {
                std::lock_guard<std::mutex> lk(g_target.mtx);
                px = g_target.px; py = g_target.py;
                vx = g_target.vx; vy = g_target.vy;
                ff_sur[0] = g_target.ff_sur[0];
                ff_sur[1] = g_target.ff_sur[1];
                clear_seq[0] = g_target.int_clear_seq[0];
                clear_seq[1] = g_target.int_clear_seq[1];
                clear_sign[0] = g_target.int_clear_sign[0];
                clear_sign[1] = g_target.int_clear_sign[1];
                le = g_target.l_est_ms;
                valid = g_target.valid; tp = g_target.t_pub;
                bw = g_target.bw; bh = g_target.bh;
            }
            for (int ax = 0; ax < 2; ++ax) {
                if (clear_seq[ax] != st.seen_clear_seq[ax]) {
                    st.seen_clear_seq[ax] = clear_seq[ax];
                    float& iv = (ax == 0) ? st.int_x : st.int_y;
                    if (clear_sign[ax] == 0 || (float)clear_sign[ax] * iv < 0.0f) {
                        iv = 0.0f;
                    }
                }
            }

            const double age = elapsed_ms(now, tp);
            if (valid && age < TARGET_STALE_MS) {
                const float max_v = g_max_v.load(), fov_r = g_fov_radius.load();
                float max_vx = max_v, max_vy = max_v;
                if (in.pad) {
                    max_vx = std::min(max_v, gain_pad_eff(spd_axis(ads, 0)) / 1000.0f);
                    max_vy = std::min(max_v, gain_pad_eff(spd_axis(ads, 1)) / 1000.0f);
                }
                const float frame_dt = 1000.0f / (float)std::max(1, in.cam_fps);
                const float Lc = le + KFIU_CTRL_FRAME_MARGIN * frame_dt;
                const auto cp = own_motion_ledger().at(shift_ms(tp, -(double)Lc));
                const auto cn = own_motion_ledger().cum();
                const float ifx = sc.x * (float)(cn.first - cp.first);
                const float ify = sc.y * (float)(cn.second - cp.second);

                const float W = (float)age + Lc;
                float ex = px + vx * W - ifx;
                float ey = py + vy * W - ify;

                const int lead = g_lead.load();
                if (lead > 0 && bw > 0.0f) {
                    ex += lead_clamped_axis_px(lead, bw, vx, 0.5f);
                    const float yft = 1.0f - std::clamp(g_y_off_pct.load() * 0.01f, 0.0f, 1.0f);
                    ey += lead_clamped_axis_px(lead, bh, vy, yft);
                }

                const float r_raw = std::hypot(ex, ey);
                const int smooth = g_smooth.load();
                float efx = ex, efy = ey;
                if (left && smooth > 0) {
                    const float hy = smooth_half_h(smooth, bh);
                    const float hx = smooth_half_w(smooth, bw);
                    efx = smooth_axis(ex, hx, BOX_CENTER_GAIN);
                    efy = smooth_axis(ey, hy, BOX_CENTER_GAIN);
                }

                const float r = std::hypot(efx, efy);
                const float L = std::max(1.0f, le);
                const float wn = (90.0f - KFIU_PM_DEG) * 3.14159265358979f / 180.0f / L;
                const float kp = 2.0f * KFIU_ZETA * wn;
                const float ki = wn * wn;

                // 方向椭圆速度上限: 两轴同帽时退化为 max_v, pad 非对称帽时沿目标方向取满偏上限
                const float max_v_dir = (r > 0.0f)
                    ? (r / std::hypot(efx / std::max(max_vx, 1e-6f), efy / std::max(max_vy, 1e-6f)))
                    : std::min(max_vx, max_vy);
                const float brake_dist = KFIU_BRAKE_FACTOR * max_v_dir * L;
                const float boundary = KFIU_BOUND_FRAC * brake_dist;
                const float gap = 1.0f - std::clamp(((float)age - frame_dt) / L, 0.0f, 1.0f);

                float vcx = 0.0f, vcy = 0.0f;
                if (r > brake_dist + boundary) {
                    const float scale = (r > 0.0f) ? (max_v_dir / r) : 0.0f;
                    vcx = std::clamp(efx * scale, -max_vx, max_vx);
                    vcy = std::clamp(efy * scale, -max_vy, max_vy);
                    st.int_x = st.int_y = 0.0f;
                } else {
                    const float gate = KFIU_I_GATE / (KFIU_I_GATE + r);
                    const float i_lim_x = max_vx / std::max(ki, 1e-9f);
                    const float i_lim_y = max_vy / std::max(ki, 1e-9f);
                    const float vx_pi = kp * efx + ki * st.int_x;
                    const float vy_pi = kp * efy + ki * st.int_y;

                    if (r_raw > fov_r) {
                        st.int_x = st.int_y = 0.0f;
                    } else {
                        auto update_int = [&](float ea, float vp, float max_va, float i_lim, float& iv) {
                            const bool wind = (vp > max_va && ea > 0.0f) || (vp < -max_va && ea < 0.0f);
                            if (!wind) {
                                const float cg = (ea * iv >= 0.0f)
                                    ? std::max(0.0f, 1.0f - std::min(1.0f, std::fabs(vp) / std::max(max_va, 1e-6f)))
                                    : 1.0f;
                                iv = std::clamp(iv + ea * TICK_MS * gate * cg, -i_lim, i_lim);
                            }
                        };
                        update_int(efx, vx_pi, max_vx, i_lim_x, st.int_x);
                        update_int(efy, vy_pi, max_vy, i_lim_y, st.int_y);
                    }

                    const float vx_c = std::clamp(vx_pi, -max_vx, max_vx);
                    const float vy_c = std::clamp(vy_pi, -max_vy, max_vy);
                    float vx_b = vx_c, vy_b = vy_c;
                    if (r > brake_dist && boundary > 0.0f) {
                        const float b = (r - brake_dist) / boundary;
                        const float bs = max_v_dir / r;
                        vx_b = b * (efx * bs) + (1.0f - b) * vx_c;
                        vy_b = b * (efy * bs) + (1.0f - b) * vy_c;
                    }
                    vcx = std::clamp(vx_b + gap * ff_sur[0] * vx, -max_vx, max_vx);
                    vcy = std::clamp(vy_b + gap * ff_sur[1] * vy, -max_vy, max_vy);
                }

                if (in.pad) {
                    out.vx = vcx;
                    out.vy = vcy;
                } else {
                    cmd_dx_px = (double)vcx * TICK_MS + (double)in.real_x * (double)sc.x;
                    cmd_dy_px = (double)vcy * TICK_MS + (double)in.real_y * (double)sc.y;
                    st.rem_x += vcx * TICK_MS / sc.x;
                    st.rem_y += vcy * TICK_MS / sc.y;
                    const int sx = std::clamp((int)std::trunc(st.rem_x), -CMD_COUNT_CLAMP, CMD_COUNT_CLAMP);
                    const int sy = std::clamp((int)std::trunc(st.rem_y), -CMD_COUNT_CLAMP, CMD_COUNT_CLAMP);
                    st.rem_x -= sx;
                    st.rem_y -= sy;
                    fx += sx;
                    fy += sy;
                }
            } else {
                st.rem_x = st.rem_y = 0.0f;
                st.int_x = st.int_y = 0.0f;
            }
        } else {
            st.rem_x = st.rem_y = 0.0f;
            st.int_x = st.int_y = 0.0f;
        }
    }

    if (!in.pad) {
        fx = std::clamp(fx, -32768, 32767);
        fy = std::clamp(fy, -32768, 32767);
        in.rpt[3] = fx & 0xFF; in.rpt[4] = fx >> 8;
        in.rpt[5] = fy & 0xFF; in.rpt[6] = fy >> 8;
        g_counts.add(now, (int)fx, (int)fy);
        g_cmd_hist.add(now, cmd_dx_px, cmd_dy_px);
    }
}

} // namespace

void control_apply(int cam_fps, uint8_t* rpt, int16_t real_x, int16_t real_y,
                   std::chrono::steady_clock::time_point now) {
    LawIn in;
    in.cam_fps = cam_fps;
    in.real_x = real_x;
    in.real_y = real_y;
    in.btns = (uint16_t)(rpt[1] | (rpt[2] << 8));
    in.rpt = rpt;
    in.now = now;
    LawOut out;
    law_tick(in, out);
}

bool control_apply_pad(int cam_fps, uint16_t btns, float& out_vx, float& out_vy,
                       std::chrono::steady_clock::time_point now) {
    LawIn in;
    in.cam_fps = cam_fps;
    in.btns = btns;
    in.pad = true;
    in.now = now;
    LawOut out;
    law_tick(in, out);
    out_vx = out.vx;
    out_vy = out.vy;
    return out.gate;
}
