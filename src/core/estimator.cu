// ============================================================================
//  estimator.cu — kf_iu 输入不确定度 Kalman 跟踪器实现:
//    无偏 L_est = 1.0·L 延迟带扫描 → 一阶差分在线噪声地板 R_est →
//    延迟带输入不确定度注入 var_L → 两帧 ±3σ 截断确认与 v_res 机动判别 →
//    单帧反向惊讶门 ff_sur → TargetState 发布。
// ============================================================================

#include "core/estimator.h"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "core/state.h"
#include "io/pad_output.h"

void kfiu_steady_P(double R, double dt, double out_P[3]) {
    const double sa2 = (double)KFIU_Q_V * (double)KFIU_Q_V;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double q00 = sa2 * dt4 / 4.0;
    const double q01 = sa2 * dt3 / 2.0;
    const double q11 = sa2 * dt2;
    double p00 = R, p01 = 0.0, p11 = q11;
    for (int i = 0; i < 100; ++i) {
        const double pp00 = p00 + 2.0 * dt * p01 + dt2 * p11 + q00;
        const double pp01 = p01 + dt * p11 + q01;
        const double pp11 = p11 + q11;
        const double S = pp00 + R;
        const double k0 = pp00 / S;
        const double k1 = pp01 / S;
        p00 = (1.0 - k0) * pp00;
        p01 = (1.0 - k0) * pp01;
        p11 = std::max(1e-12, pp11 - k1 * pp01);
    }
    out_P[0] = p00;
    out_P[1] = p01;
    out_P[2] = p11;
}

namespace {

inline double pair_axis(const std::pair<double, double>& p, int ax) {
    return ax == 0 ? p.first : p.second;
}

void own_motion_band(const CountsHistory& ledger, bool is_pad, double scale_ax,
                     std::chrono::steady_clock::time_point t_k, double dt,
                     double l_est, int ax,
                     double& out_Fa, double& out_BL) {
    // 估计器侧无偏使用 L_est = 1.0·L, 新息无需额外偏置清洗
    const auto ta = shift_ms(t_k, -l_est);
    out_Fa = scale_ax * (pair_axis(ledger.at(ta), ax) - pair_axis(ledger.at(shift_ms(ta, -dt)), ax));

    const double delta = (double)KFIU_BAND_FRAC * l_est;
    const double lo_off = -l_est - delta;
    const double hi_off = -l_est + delta;
    const double step = (hi_off - lo_off) / (double)KFIU_SCAN_STEPS;

    auto cmd_disp = [&](std::chrono::steady_clock::time_point tau) -> double {
        if (is_pad) {
            return scale_ax * (pair_axis(ledger.at(tau), ax) - pair_axis(ledger.at(shift_ms(tau, -dt)), ax));
        }
        return pair_axis(g_cmd_hist.at(tau), ax) - pair_axis(g_cmd_hist.at(shift_ms(tau, -dt)), ax);
    };

    double fmin = cmd_disp(ta);
    double fmax = fmin;
    for (int j = 0; j <= KFIU_SCAN_STEPS; ++j) {
        const double off = lo_off + (double)j * step;
        const double f = cmd_disp(shift_ms(t_k, off));
        if (f < fmin) fmin = f;
        if (f > fmax) fmax = f;
    }
    out_BL = fmax - fmin;
}

void reset_filter_state(EstimatorState& st, float best_dx, float best_dy,
                        const double R_floor[2], double fdt,
                        bool bump_clear_seq, int8_t clear_sign[2]) {
    st.e[0] = (double)best_dx;
    st.e[1] = (double)best_dy;
    st.v[0] = 0.0;
    st.v[1] = 0.0;
    for (int ax = 0; ax < 2; ++ax) {
        kfiu_steady_P(R_floor[ax], fdt, st.P[ax]);
        st.R_est[ax] = R_floor[ax];
        st.d_ema[ax] = std::sqrt(R_floor[ax]) * KFIU_SQRT_4_OVER_PI;
        st.nu_c_prev[ax] = 0.0;
        st.have_prev[ax] = false;
        st.ff_sur[ax] = 1.0;
        st.z_prev[ax] = 0.0;
        st.z_meas_prev[ax] = (ax == 0) ? (double)best_dx : (double)best_dy;
        st.v_res_prev[ax] = 0.0;
        st.last_bl[ax] = 0.0;
        if (bump_clear_seq) {
            ++st.int_clear_seq[ax];
            clear_sign[ax] = 0;
        }
    }
    st.filt_init = true;
}

} // namespace

float estimator_step(EstimatorState& st, std::chrono::steady_clock::time_point now,
                     bool found, float best_dx, float best_dy,
                     float box_w, float box_h, float l_est, float max_v,
                     int cam_fps) {
    const double frame_dt_ms = st.have_frame_prev
        ? std::clamp(elapsed_ms(now, st.t_frame_prev), 1.0, 100.0)
        : (double)KFIU_DT0;
    st.t_frame_prev = now;
    st.have_frame_prev = true;

    const double raw_dt = st.filt_init ? elapsed_ms(now, st.t_prev) : (double)KFIU_DT0;
    const double dt = std::clamp(raw_dt, 1.0, 100.0);

    const CountsHistory& ledger = own_motion_ledger();
    const LedgerPxScale sc = own_motion_scale();
    const bool is_pad = own_motion_is_pad();
    const bool ads = ads_down();
    const double sc_ax[2] = {(double)sc.x, (double)sc.y};
    double max_v_ax[2] = {(double)max_v, (double)max_v};
    if (is_pad) {
        max_v_ax[0] = std::min((double)max_v, (double)gain_pad_eff(spd_axis(ads, 0)) / 1000.0);
        max_v_ax[1] = std::min((double)max_v, (double)gain_pad_eff(spd_axis(ads, 1)) / 1000.0);
    }

    const double R_sens = (double)KFIU_NOISE_STD * (double)KFIU_NOISE_STD;
    const double R_floor[2] = {
        is_pad ? R_sens : R_sens + 0.25 * sc_ax[0] * sc_ax[0],
        is_pad ? R_sens : R_sens + 0.25 * sc_ax[1] * sc_ax[1]
    };
    const double fdt = 1000.0 / (double)std::max(1, cam_fps);

    int8_t clear_sign[2] = {0, 0};

    if (found) {
        st.t_prev = now;
        const bool stale_relock = st.filt_init && raw_dt >= (double)TARGET_STALE_MS;
        if (!st.filt_init || stale_relock) {
            reset_filter_state(st, best_dx, best_dy, R_floor, fdt, stale_relock, clear_sign);
        } else {
            const double zs[2] = {(double)best_dx, (double)best_dy};
            double Fas[2] = {0.0, 0.0}, BLs[2] = {0.0, 0.0}, nus[2] = {0.0, 0.0};
            const double l_safe = std::max(1.0, (double)l_est);
            for (int ax = 0; ax < 2; ++ax) {
                own_motion_band(ledger, is_pad, sc_ax[ax], now, dt, l_safe, ax,
                                Fas[ax], BLs[ax]);
                nus[ax] = zs[ax] - (st.e[ax] + st.v[ax] * dt - Fas[ax]);
            }

            if (std::hypot(nus[0], nus[1]) > (double)TRACK_JUMP_GATE) {
                reset_filter_state(st, best_dx, best_dy, R_floor, fdt, true, clear_sign);
            } else {
                const double r_ema = 1.0 - std::exp(-dt / (double)KFIU_R_EMA_TAU);
                const double sa2 = (double)KFIU_Q_V * (double)KFIU_Q_V;
                const double dt2 = dt * dt;
                const double dt3 = dt2 * dt;
                const double dt4 = dt2 * dt2;
                const double q00 = sa2 * dt4 / 4.0;
                const double q01 = sa2 * dt3 / 2.0;
                const double q11 = sa2 * dt2;

                for (int ax = 0; ax < 2; ++ax) {
                    const double p00 = st.P[ax][0];
                    const double p01 = st.P[ax][1];
                    const double p11 = st.P[ax][2];
                    const double nu = nus[ax];
                    const double bl = BLs[ax];
                    st.last_bl[ax] = bl;

                    const double var_L = (double)KFIU_U_SCALE * bl * bl;
                    const double pp00_clean = p00 + 2.0 * dt * p01 + dt2 * p11 + q00;
                    const double nu_c = nu;

                    if (st.have_prev[ax] && bl <= 0.5 * max_v_ax[ax] * dt) {
                        const double d_abs = std::fabs(nu_c - st.nu_c_prev[ax]);
                        st.d_ema[ax] += r_ema * (std::min(d_abs, 3.0 * st.d_ema[ax]) - st.d_ema[ax]);
                        const double ratio = st.d_ema[ax] / KFIU_SQRT_4_OVER_PI;
                        const double r_raw = ratio * ratio - pp00_clean - var_L;
                        if (r_raw <= (double)KFIU_R_DEAD_MULT * R_sens) {
                            st.R_est[ax] = R_floor[ax];
                        } else {
                            st.R_est[ax] = std::min((double)KFIU_R_MAX, std::max(R_floor[ax], r_raw));
                        }
                    }
                    st.nu_c_prev[ax] = nu_c;
                    st.have_prev[ax] = true;

                    const double R = st.R_est[ax];
                    double pp00 = pp00_clean + var_L;
                    double pp01 = p01 + dt * p11 + q01;
                    double pp11 = p11 + q11;
                    double S = pp00 + R;
                    const double sig_s = std::sqrt(std::max(S, 1e-6));
                    const double z_norm = nu / sig_s;
                    const double z_cap = std::sqrt((double)KFIU_NIS_THR);
                    const double zc = std::clamp(z_norm, -z_cap, z_cap);

                    if (nu * st.v[ax] < 0.0 && std::fabs(z_norm) > (double)KFIU_SUR_SIGMA) {
                        st.ff_sur[ax] = 1.0 / (1.0 + (std::fabs(z_norm) - (double)KFIU_SUR_SIGMA));
                    } else {
                        st.ff_sur[ax] = 1.0;
                    }

                    const double v_res = ((zs[ax] - st.z_meas_prev[ax]) + Fas[ax]) / dt - st.v[ax];
                    bool maneuver = false;
                    const double z_sum = zc + st.z_prev[ax];
                    const bool two_frame = (zc * st.z_prev[ax] > 0.0) &&
                                           (0.5 * z_sum * z_sum > (double)KFIU_NIS_THR);
                    if (two_frame) {
                        maneuver = true;
                        const double v_eff = (v_res * nu > 0.0 && st.v_res_prev[ax] * nu > 0.0)
                                                 ? std::min(std::fabs(v_res), std::fabs(st.v_res_prev[ax]))
                                                 : 0.0;
                        const double ex_v = v_eff * v_eff;
                        const double dv = (pp11 < 1.0) ? std::min(1.0 - pp11, ex_v) : 0.0;
                        pp11 += dv;
                        pp01 += dt * dv;
                        pp00 += std::max(dt2 * dv, std::max(0.0, nu * nu - S));
                        S = pp00 + R;
                        if (dv > 0.0) {
                            ++st.int_clear_seq[ax];
                            clear_sign[ax] = (nu > 0.0) ? 1 : (nu < 0.0) ? -1 : 0;
                        }
                    }

                    const double k0 = pp00 / S;
                    const double k1 = pp01 / S;
                    const double a0 = 1.0 - k0;
                    st.P[ax][0] = a0 * pp00;
                    st.P[ax][1] = a0 * pp01;
                    st.P[ax][2] = std::max(1e-12, pp11 - k1 * pp01);
                    const double ep = st.e[ax] + st.v[ax] * dt - Fas[ax];
                    st.e[ax] = ep + k0 * nu;
                    st.v[ax] = std::clamp(st.v[ax] + k1 * nu, -max_v_ax[ax], max_v_ax[ax]);
                    st.z_meas_prev[ax] = zs[ax];
                    st.v_res_prev[ax] = v_res;
                    st.z_prev[ax] = maneuver ? 0.0 : zc;
                }
            }
        }

        {
            std::lock_guard<std::mutex> lk(g_target.mtx);
            g_target.px = (float)st.e[0];
            g_target.py = (float)st.e[1];
            g_target.vx = (float)st.v[0];
            g_target.vy = (float)st.v[1];
            g_target.ff_sur[0] = (float)st.ff_sur[0];
            g_target.ff_sur[1] = (float)st.ff_sur[1];
            for (int ax = 0; ax < 2; ++ax) {
                if (st.int_clear_seq[ax] != g_target.int_clear_seq[ax]) {
                    g_target.int_clear_seq[ax] = st.int_clear_seq[ax];
                    g_target.int_clear_sign[ax] = clear_sign[ax];
                }
            }
            g_target.bw = box_w;
            g_target.bh = box_h;
            g_target.l_est_ms = l_est;
            g_target.t_pub = now;
            g_target.valid = true;
        }
    } else {
        std::lock_guard<std::mutex> lk(g_target.mtx);
        g_target.valid = false;
    }
    return (float)frame_dt_ms;
}
