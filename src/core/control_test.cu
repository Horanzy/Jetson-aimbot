// ============================================================================
//  control_test — build/control_test 单测 (scripts/compile.sh 构建并执行一次):
//    [1] spd=100 即基线: 干净合成目标下实发 counts 等于基线灵敏度 1 px/count 的
//        手算值 (即 1 count = 1 px), 且不顶 ±120 的量化钳制
//    [2] 逐轴独立: spdx 翻倍 → x 的 counts 翻倍而 y 不变; 反之只有 spdy 动 y
//    [3] ADS 当拍切换: 右键按下那一拍即整套换 adsspd 那一对, 并把键位状态导出到
//        g_ads_down 供逐帧消费者取同一状态
//    [4] 三消费者共用同一份逐轴有效灵敏度 s_hid_now: 注入换算 (v·TICK_MS/s)、
//        在飞补偿 (s·Δcounts) 与估计器自身运动补偿 (预测减法/清洗创新/自身加速度
//        活动门) 在同一状态下取同一值, 且随 spd 成比例变化
//    [5] 夹取: spd_clamp 的 [SPD_MIN, SPD_MAX] 带 (CLI 与热参共用的唯一定义点)
//    [6] 热参路径: spdx 改后下一拍生效; 非数值与不在白名单里的 key 被拒绝
//    [7] 标定回写: 三套输出各写各的延迟 VAR (整体逐字比对: 只动自己那一格的那一个
//        字符区间), 模板的守卫写法与行内注释原样保住; 裸行/缺行两种落点各有一种写法
//    [8] 开火期瞄准框: 几何 (竖直死区高度 % → 半高, 横向宽 = 一半)、软死区的恒等/
//        箱内增益 c/远场偏移 (1−c)h/奇对称/单调、smooth_clamp 带与热参路径
//    [9] 追踪超前: 绝对方向取反、速度饱和、静止=0、逐轴夹在检测框内 (永不越框)、
//        lead_clamp 带与热参路径
//  全部断言通过输出 ALL PASS 并返回 0; 任一断言失败返回非零 (compile.sh 的 set -e
//  终止编译)。
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <string>

#include <sys/stat.h>
#include <unistd.h>

#include "core/calib.h"
#include "core/control.h"
#include "core/estimator.h"
#include "core/state.h"
#include "io/calib_run.h"      // CAL_VAR_HID/CAL_VAR_PAD/CAL_VAR_P5G (回写 VAR 名)
#include "io/hotctl.h"
#include "io/pad_output.h"

static int g_fail = 0;

#define CHECK(cond, msg) do { \
    if (cond) { std::cout << "  ok  " << msg << "\n"; } \
    else { std::cerr << "  FAIL " << msg << "\n"; ++g_fail; } \
} while (0)

// 与律同式的设计量: kp = 2ζ·wn, wn = (90°−PM)π/180/L (L = 本测注入的标定延迟)
static const double T_L = 50.0;
static double kp_for(double L_ms) {
    return 2.0 * (double)KFIU_ZETA * (90.0 - (double)KFIU_PM_DEG) * 3.14159265358979
           / 180.0 / L_ms;
}
// 实发 counts 的期望 = trunc(v·TICK_MS/s_eff)
static int counts_expected(double v_px_per_ms, double s_eff) {
    return (int)std::trunc(v_px_per_ms * (double)TICK_MS / s_eff);
}
// 律对静止目标的该轴命令 (px/ms): v = kp·(目标 px − 在飞像素) — 由 header 常量导出
static double cmd_px(double px, double in_flight_px) { return kp_for(T_L) * (px - in_flight_px); }

// 账本推进到指定的累计 counts (add 记增量)
static void ledger_set(std::chrono::steady_clock::time_point t, long long cx, long long cy) {
    auto cur = g_counts.cum();
    g_counts.add(t, (int)(cx - cur.first), (int)(cy - cur.second));
}
// 查询时刻 tq 两侧放一对**同累计值**的采样 (at() 在两点间线性插值, 两侧同值 ⇒
//   查询值与之逐位相等)。查询时刻落在 Lc 的 float 舍入之内, 只在单侧放点会插出
//   半程值, 故平台的宽度 (2ms) 远大于该舍入。
static void ledger_plateau(std::chrono::steady_clock::time_point tq, long long cx, long long cy) {
    ledger_set(shift_ms(tq, -2.0), cx, cy);
    ledger_set(shift_ms(tq, 2.0), cx, cy);
}

// 透传一拍: 清零跨拍控制状态 (量化余量/积分器/标定相位) 与账本
static void reset_tick() {
    control_reset();
    g_aim_enabled.store(false);
    uint8_t r[HID_REPORT_LEN] = {};
    control_apply(120, r, 0, 0);
    g_counts.clear();
    g_cmd_hist.clear();
}

// 设置一个干净目标: 静止 (v̂=0)、无惊讶门衰减
static void arm_target(float px, float py) {
    g_target.reset();
    std::lock_guard<std::mutex> lk(g_target.mtx);
    g_target.px = px; g_target.py = py;
    g_target.l_est_ms = (float)T_L;
    g_target.valid = true;
    g_target.t_pub = shift_ms(std::chrono::steady_clock::now(), -10.0);
}

// 被考察的一拍: 键位 → 报文 → 取实发 counts (int16 LE)
static void fire_tick(uint16_t btn, int& cx, int& cy) {
    uint8_t r[HID_REPORT_LEN] = {};
    r[1] = (uint8_t)(btn & 0xFF); r[2] = (uint8_t)(btn >> 8);
    g_aim_enabled.store(true);
    control_apply(120, r, 0, 0);
    cx = (int)(int16_t)(r[3] | (r[4] << 8));
    cy = (int)(int16_t)(r[5] | (r[6] << 8));
}

// 一次完整测量: 清态 → (可选)植入在飞 counts → 设目标 → 报键位 → 取 counts
static void measure(float px, float py, uint16_t btn, int& cx, int& cy,
                    const std::function<void(std::chrono::steady_clock::time_point)>& seed
                        = nullptr) {
    reset_tick();
    arm_target(px, py);
    if (seed) {
        std::lock_guard<std::mutex> lk(g_target.mtx);
        seed(g_target.t_pub);
    }
    fire_tick(btn, cx, cy);
}

int main() {
    std::cout << "== control_test: 拉枪速度倍率 (spd) 落点 ==\n";
    g_max_v.store(20.0f);                 // 抬高速度帽: 本测考察换算刻度, 不考察钳制
    g_fov_radius.store(1000.0f);          // 扩大 FOV: 免积分器重置路径
    g_aim_mode.store(2);                  // -k both: 左键与右键都触发
    g_spd_x.store(SPD_BASE); g_spd_y.store(SPD_BASE);
    g_ads_spd_x.store(SPD_BASE); g_ads_spd_y.store(SPD_BASE);

    std::cout << "[1] spd=100 即基线 (1 count = 1 px)\n";
    {
        const double v = cmd_px(180.0, 0.0);
        int cx = 0, cy = 0;
        measure(180.0f, 0.0f, LEFT_KEY, cx, cy);
        std::printf("      vcx=%.4f px/ms → counts=(%d,%d); 基线尺度 %d\n",
                    v, cx, cy, counts_expected(v, S_HID_BASE));
        CHECK(cx == counts_expected(v, S_HID_BASE),
              "spd=100: 实发 counts = 基线灵敏度 (1 px/count) 下算出的值");
        CHECK(cx == (int)std::trunc(v) && cx > 0,
              "spd=100: 一拍 1 count = 1 px —— 实发 counts 就是命令的像素数");
        CHECK(std::abs(cx) < 120, "counts 远小于 ±120 量化钳制 (换算错到别的刻度会顶到 120)");
        CHECK(cy == 0, "静止目标的另一轴不发 counts");
    }

    std::cout << "[1b] 纯透传 (-a n): 不注入任何 counts\n";
    {
        g_aim_enabled.store(false);
        uint8_t r[HID_REPORT_LEN] = {};
        r[1] = (uint8_t)(LEFT_KEY & 0xFF);
        control_apply(120, r, -37, 19);
        const int cx = (int)(int16_t)(r[3] | (r[4] << 8));
        const int cy = (int)(int16_t)(r[5] | (r[6] << 8));
        CHECK(cx == -37 && cy == 19,
              "接管关闭: 报文位移 = 真实鼠标位移逐位 (律的注入与倍率一概不参与)");
        g_aim_enabled.store(true);
    }

    std::cout << "[2] 逐轴独立 (spdx 只管 x, spdy 只管 y)\n";
    {
        const double v = cmd_px(180.0, 0.0);
        const int base = counts_expected(v, S_HID_BASE);
        const int dbl  = counts_expected(v, S_HID_BASE * 100.0 / 200.0);
        int cx = 0, cy = 0;
        g_spd_x.store(200); g_spd_y.store(100);
        measure(180.0f, 180.0f, LEFT_KEY, cx, cy);
        std::printf("      spdx=200 spdy=100 → counts=(%d,%d); 期望 (%d,%d)\n", cx, cy, dbl, base);
        CHECK(cx == dbl, "spdx=200: x 有效灵敏度减半 → 同一命令的 counts 翻倍");
        CHECK(cy == base, "spdy=100: y 与基线相同 (x 的倍率不串到 y)");
        g_spd_x.store(100); g_spd_y.store(200);
        measure(180.0f, 180.0f, LEFT_KEY, cx, cy);
        CHECK(cx == base, "spdx=100: x 回到基线 (y 的倍率不串到 x)");
        CHECK(cy == dbl, "spdy=200: y 的 counts 翻倍");
        g_spd_x.store(400);
        measure(180.0f, 180.0f, LEFT_KEY, cx, cy);
        CHECK(cx == counts_expected(v, S_HID_BASE * 100.0 / 400.0),
              "spdx=400: counts 随显示值走完整区间, 无隐藏比例");
        g_spd_x.store(SPD_BASE); g_spd_y.store(SPD_BASE);
    }

    std::cout << "[3] ADS 键: 按住那一拍整套换 adsspd\n";
    {
        const double v = cmd_px(180.0, 0.0);
        int cx = 0, cy = 0;
        const int base = counts_expected(v, S_HID_BASE);
        g_ads_spd_x.store(200); g_ads_spd_y.store(400);
        measure(180.0f, 180.0f, LEFT_KEY, cx, cy);
        CHECK(!ads_down(), "只按左键: 导出的 ADS 状态 = 未按住");
        CHECK(cx == base && cy == base, "只按左键: 用腰射对 spdx/spdy (100/100)");
        measure(180.0f, 180.0f, (uint16_t)(LEFT_KEY | RIGHT_KEY), cx, cy);
        std::printf("      按住右键那拍 → counts=(%d,%d); ADS 期望 (%d,%d)\n", cx, cy,
                    counts_expected(v, S_HID_BASE * 100.0 / 200.0),
                    counts_expected(v, S_HID_BASE * 100.0 / 400.0));
        CHECK(ads_down(), "按住右键那一拍: 导出的 ADS 状态 = 按住");
        CHECK(cx == counts_expected(v, S_HID_BASE * 100.0 / 200.0),
              "按住那一拍 x 即用 adsspdx (200), 无需再过一拍");
        CHECK(cy == counts_expected(v, S_HID_BASE * 100.0 / 400.0),
              "按住那一拍 y 即用 adsspdy (400), 逐轴独立");
        g_ads_spd_x.store(SPD_BASE); g_ads_spd_y.store(SPD_BASE);
    }

    std::cout << "[4] 三消费者共用同一份逐轴有效灵敏度\n";
    {
        const double v = cmd_px(180.0, 0.0);
        const float s100 = s_hid_now(false, 0);
        int cx = 0, cy = 0;
        measure(180.0f, 0.0f, LEFT_KEY, cx, cy);
        CHECK(std::fabs((double)cx * s100 - v * (double)TICK_MS) < 1.0,
              "注入换算: counts × s_hid_now = 命令的像素数 (同一刻度)");
        // 在飞补偿: 飞行窗内植入 5 counts → 折成像素后从 ê 里减掉
        //   控制/Smith 预测侧使用 L_ctrl = L + 0.50 * frame_dt
        const auto seed_flight = [](std::chrono::steady_clock::time_point tp) {
            const double lc = T_L + (double)KFIU_CTRL_FRAME_MARGIN * (1000.0 / 120.0);
            const auto tq = shift_ms(tp, -lc);
            ledger_plateau(tq, 0, 0);                   // 窗外基准: 查询值 = 0
            ledger_set(shift_ms(tq, 4.0), 5, 0);        // 窗内: 在飞 5 counts
        };
        int ax = 0, ay = 0;
        measure(180.0f, 0.0f, LEFT_KEY, ax, ay, seed_flight);
        const int exp100 = counts_expected(cmd_px(180.0, 5.0 * s100), s100);
        std::printf("      在飞 5 counts: spd=100 → counts=%d (无在飞时 %d); 期望 %d\n",
                    ax, cx, exp100);
        CHECK(ax == exp100,
              "在飞补偿: 5 counts 以 s_hid_now 折成像素 (spd=100 即 5px) 从 ê 里减掉");
        g_spd_x.store(200);
        measure(180.0f, 0.0f, LEFT_KEY, ax, ay, seed_flight);
        const float s200 = s_hid_now(false, 0);
        CHECK(std::fabs(s200 * 2.0f - s100) < 1e-6f, "spd 翻倍 → 该轴有效灵敏度减半");
        CHECK(ax == counts_expected(cmd_px(180.0, 5.0 * s200), s200),
              "在飞补偿随 spd 成比例变化 (命令放大多少, 补偿跟随多少)");
        g_spd_x.store(SPD_BASE);
        // 估计器自身运动补偿: 帧窗 [t1-L_est-dt, t1-L_est] 内植入已知 counts, 发布值可精确手算
        const auto est_case = [](int spd, float& out_px, float& out_py) {
            g_spd_x.store(spd); g_spd_y.store(spd);
            EstimatorState est;
            g_counts.clear();
            g_cmd_hist.clear();
            auto t0 = std::chrono::steady_clock::now();
            estimator_step(est, t0, true, 0.0f, 0.0f, 100.0f, 220.0f, (float)T_L, 20.0f, 120);
            auto t1 = shift_ms(t0, 10.0);
            ledger_plateau(shift_ms(t1, -60.0), 0, 0);      // 飞行窗 [t1−60, t1−50]:
            ledger_set(shift_ms(t1, -55.0), 10, 4);         //   窗内 Δcounts = (10,4)
            ledger_plateau(shift_ms(t1, -50.0), 10, 4);
            estimator_step(est, t1, true, -8.0f, -3.0f, 100.0f, 220.0f, (float)T_L, 20.0f, 120);
            std::lock_guard<std::mutex> lk(g_target.mtx);
            out_px = g_target.px; out_py = g_target.py;
        };
        const auto k0_for_s = [](double s) {
            const double R = (double)KFIU_NOISE_STD * (double)KFIU_NOISE_STD + 0.25 * s * s;
            double P[3] = {};
            kfiu_steady_P(R, (double)KFIU_DT0, P);
            const double dt = 10.0;
            const double sa2 = (double)KFIU_Q_V * (double)KFIU_Q_V;
            const double q00 = sa2 * dt * dt * dt * dt / 4.0;
            const double pp00 = P[0] + 2.0 * dt * P[1] + dt * dt * P[2] + q00;
            return pp00 / (pp00 + R);
        };
        const double k0_100 = k0_for_s(s100);
        const double k0_200 = k0_for_s(s100 * 0.5);
        const auto pred = [&](double s, double k0, double counts, double obs) {
            return (float)(-s * counts + k0 * (obs + s * counts));
        };
        float px1, py1, px2, py2;
        est_case(SPD_BASE, px1, py1);
        est_case(SPD_BASE * 2, px2, py2);                   // spd=200 → 有效灵敏度减半
        g_spd_x.store(SPD_BASE); g_spd_y.store(SPD_BASE);
        std::printf("      估计器 s=%.2f → (%.3f,%.3f); s=%.2f → (%.3f,%.3f); 手算 (%.3f,%.3f)/(%.3f,%.3f)\n",
                    s100, px1, py1, s100 * 0.5f, px2, py2,
                    pred(s100, k0_100, 10.0, -8.0), pred(s100, k0_100, 4.0, -3.0),
                    pred(s100 * 0.5, k0_200, 10.0, -8.0), pred(s100 * 0.5, k0_200, 4.0, -3.0));
        CHECK(std::fabs(px1 - pred(s100, k0_100, 10.0, -8.0)) < 1e-3f
              && std::fabs(py1 - pred(s100, k0_100, 4.0, -3.0)) < 1e-3f,
              "估计器自身运动补偿: 预测减法的逐轴 s 与注入同一份 (发布值与手算相符)");
        CHECK(std::fabs(px2 - pred(s100 * 0.5, k0_200, 10.0, -8.0)) < 1e-3f
              && std::fabs(py2 - pred(s100 * 0.5, k0_200, 4.0, -3.0)) < 1e-3f,
              "估计器补偿随 spd 成比例变化 (与注入/在飞补偿同源)");
        CHECK(std::fabs(px2 - px1) > 1.0f,
              "刻度确实进到了预测减法, 而非只改了个变量");
    }

    std::cout << "[5] spd 夹取带 [SPD_MIN, SPD_MAX]\n";
    {
        CHECK(spd_clamp(0) == SPD_MIN && spd_clamp(-5) == SPD_MIN,
              "0 与负数 → 夹到下限 (防误输入)");
        CHECK(spd_clamp(SPD_MAX + 1) == SPD_MAX && spd_clamp(999999) == SPD_MAX,
              "超上限 → 夹到上限");
        CHECK(spd_clamp(100) == 100 && spd_clamp(105) == 105 && spd_clamp(2000) == 2000,
              "带内取值一一保留 (整数步进 105/109 的用法)");
        CHECK(s_hid_eff(5) == 20.0f && s_hid_eff(2000) == 0.05f,
              "有意义的带 5..2000 = 有效灵敏度 20–0.05 px/count (本库灵敏度设计带)");
        CHECK(s_hid_eff(SPD_BASE) == S_HID_BASE && gain_pad_eff(SPD_BASE) == GAIN_PAD_BASE,
              "100 = 基线: 有效值与 base 常量相等 (hid 1.0 px/count, pad 3000 px/s)");
    }

    std::cout << "[6] 热参路径 (spdx 下一拍生效; 非法值被拒绝)\n";
    {
        CHECK(hotctl_apply("spdx", "150") && g_spd_x.load() == 150,
              "spdx=150 被接受并写入");
        const double v = cmd_px(180.0, 0.0);
        int cx = 0, cy = 0;
        measure(180.0f, 0.0f, LEFT_KEY, cx, cy);
        CHECK(cx == counts_expected(v, S_HID_BASE * 100.0 / 150.0),
              "热参改 spdx 后下一拍即生效 (无需重启/重标定)");
        CHECK(hotctl_apply("adsspdy", "90") && g_ads_spd_y.load() == 90,
              "adsspdy 逐轴独立写入");
        g_spd_x.store(SPD_BASE);
        const int keep = g_spd_x.load();
        CHECK(!hotctl_apply("spdx", "abc") && g_spd_x.load() == keep,
              "spdx=abc 被拒绝且不改动现值 (非数值)");
        CHECK(!hotctl_apply("spdx", "1e3x") && g_spd_x.load() == keep,
              "spdx=1e3x 被拒绝 (整对消费, 尾随垃圾不收)");
        CHECK(!hotctl_apply("spd", "5") && !hotctl_apply("s", "5"),
              "未知 key (拼错的 spd 与单字母缩写 s) 被拒绝");
        CHECK(hotctl_apply("spdx", "0") && g_spd_x.load() == SPD_MIN,
              "热参侧的越界值同样被夹取 (与 CLI 同一个 spd_clamp)");
        g_spd_x.store(SPD_BASE); g_ads_spd_y.store(SPD_BASE);
        CHECK(!hotctl_apply("aim", "yes") && !hotctl_apply("k", "up"),
              "既有键的非法值照旧被拒绝 (白名单语义未变)");
    }

    std::cout << "[7] 标定回写: 三套输出各写各的延迟 VAR + 守卫写法原样保住\n";
    {
        const std::string path = "/tmp/control_test_script.sh";
        // 脚本头 = 模板形态: 三格延迟各一行 —— 两行守卫写法 (一行带行内注释), 一行裸赋值,
        // 另有一行无关的守卫 VAR (它必须逐字不动)。三种落点各验一次, 比对是整文件逐字的
        // (回写只该动自己那一格的那一个字符区间)
        const std::string head = "#!/bin/bash\n"
            "MAX_SPEED=\"${MAX_SPEED:-2000}\"\n"
            "HID_L_EST=\"${HID_L_EST:-60.0}\"\n"
            "PAD_L_EST=\"${PAD_L_EST:-60.0}\"    # 手柄槽\n"
            "P5G_L_EST=60.0\n";
        { std::ofstream o(path, std::ios::trunc); o << head; }
        ::chmod(path.c_str(), 0755);
        const auto slurp = [&]() {
            std::ifstream in(path);
            return std::string((std::istreambuf_iterator<char>(in)),
                               std::istreambuf_iterator<char>()); };
        CHECK(persist_calibration(path, CAL_VAR_HID, 42.5f) && slurp() ==
              "#!/bin/bash\n"
              "MAX_SPEED=\"${MAX_SPEED:-2000}\"\n"
              "HID_L_EST=\"${HID_L_EST:-42.5}\"\n"
              "PAD_L_EST=\"${PAD_L_EST:-60.0}\"    # 手柄槽\n"
              "P5G_L_EST=60.0\n",
              "hid 槽写在自己那一格, 守卫写法与其余每一行逐字保留");
        CHECK(persist_calibration(path, CAL_VAR_PAD, 77.0f) && slurp() ==
              "#!/bin/bash\n"
              "MAX_SPEED=\"${MAX_SPEED:-2000}\"\n"
              "HID_L_EST=\"${HID_L_EST:-42.5}\"\n"
              "PAD_L_EST=\"${PAD_L_EST:-77.0}\"    # 手柄槽\n"
              "P5G_L_EST=60.0\n",
              "pad 槽: 守卫与行内注释同时保住 (已标定的 hid 槽不受影响)");
        CHECK(persist_calibration(path, CAL_VAR_P5G, 61.0f) && slurp() ==
              "#!/bin/bash\n"
              "MAX_SPEED=\"${MAX_SPEED:-2000}\"\n"
              "HID_L_EST=\"${HID_L_EST:-42.5}\"\n"
              "PAD_L_EST=\"${PAD_L_EST:-77.0}\"    # 手柄槽\n"
              "P5G_L_EST=61.0\n",
              "p5g 槽: 裸赋值行按裸赋值回写 (不凭空造守卫, 行数不变)");
        CHECK(persist_calibration(path, CAL_VAR_P5G, 58.0f) && slurp() ==
              "#!/bin/bash\n"
              "MAX_SPEED=\"${MAX_SPEED:-2000}\"\n"
              "HID_L_EST=\"${HID_L_EST:-42.5}\"\n"
              "PAD_L_EST=\"${PAD_L_EST:-77.0}\"    # 手柄槽\n"
              "P5G_L_EST=58.0\n",
              "重复回写仍落在那一格 (是替换不是追加)");
        struct stat st{};
        ::stat(path.c_str(), &st);
        CHECK((st.st_mode & 0777) == 0755, "原子替换保留执行位");
        { std::ofstream o(path, std::ios::trunc);
          o << "#!/bin/bash\nHID_L_EST=\"${HID_L_EST:-60.0}\"\n"; }   // 缺行情形
        CHECK(persist_calibration(path, CAL_VAR_P5G, 58.0f)
              && slurp() == "#!/bin/bash\nHID_L_EST=\"${HID_L_EST:-60.0}\"\nP5G_L_EST=58.0\n",
              "缺行 → 追加 (写的是调用方给的 VAR 名, 与 webui 追加同一种写法)");
        ::unlink(path.c_str());
    }

    std::cout << "\n[8] 开火期瞄准框 (软死区): 几何 / 软死区 / 夹取与热参\n";
    {
        // 几何: smooth = 竖直死区高度占检测框高的 %; 横向宽 = 一半。bbox 100×220,
        //   smooth=25 → 竖直 55px 高 (半高 27.5), 横向 12.5px 宽 (半宽 6.25)
        CHECK(std::fabs(smooth_half_h(25, 220.0f) - 27.5f) < 1e-5f,
              "smooth=25 / bbox 高 220 → 半高 27.5px");
        CHECK(std::fabs(smooth_half_w(25, 100.0f) - 6.25f) < 1e-5f,
              "smooth=25 / bbox 宽 100 → 半宽 6.25px (横向宽 = 竖直的一半)");
        CHECK(smooth_half_h(0, 220.0f) == 0.0f && smooth_half_w(0, 100.0f) == 0.0f,
              "smooth=0 → 半宽/半高 0 (关闭)");
        CHECK(std::fabs(smooth_half_h(100, 220.0f) - 110.0f) < 1e-5f
              && std::fabs(smooth_half_w(100, 100.0f) - 25.0f) < 1e-5f,
              "smooth=100 → 半高 = 框高/2, 半宽 = 框宽/4 (100% 的口径自洽)");
        CHECK(std::fabs(2.0f * smooth_half_h(25, 220.0f) / 220.0f
                        - 2.0f * smooth_half_w(25, 100.0f) / 100.0f * 2.0f) < 1e-5f,
              "竖直高度与横向宽度的百分比关系 = 2:1");

        // 软死区: h=0 或 c=1 恒等; 箱内小误差增益≈c; 远场 = e−(1−c)h (增益→1)
        const float h = 27.5f, c = BOX_CENTER_GAIN, d = 1e-3f * h;
        CHECK(smooth_axis(37.0f, 0.0f, c) == 37.0f, "h=0 → 恒等 (关闭)");
        CHECK(smooth_axis(37.0f, h, 1.0f) == 37.0f, "c=1 → 恒等 (点瞄准)");
        CHECK(std::fabs(smooth_axis(d, h, c) - c * d) < 1e-4f,
              "箱内小误差 ≈ c·e (中心回拉)");
        CHECK(std::fabs(smooth_axis(10.0f * h, h, c)
                        - (10.0f * h - (1.0f - c) * h)) < 1e-2f,
              "远场 = e − (1−c)h (偏移固定, 不随误差增长)");
        const float e0 = 5.0f * h;
        CHECK(std::fabs(smooth_axis(-e0, h, c) + smooth_axis(e0, h, c)) < 1e-4f,
              "奇对称 (横向左右一致)");
        const float g0 = (smooth_axis(d, h, c) - smooth_axis(-d, h, c)) / (2.0f * d);
        const float gF = (smooth_axis(20.0f * h + d, h, c)
                          - smooth_axis(20.0f * h - d, h, c)) / (2.0f * d);
        CHECK(std::fabs(g0 - c) < 1e-3f, "e=0 处增益 = c");
        CHECK(std::fabs(gF - 1.0f) < 1e-2f, "远场增益 = 1 (大误差/拉枪原样 — 锁的远场)");
        bool mono = true;
        for (float e = 0.0f; e < 200.0f; e += 5.0f) {
            if (smooth_axis(e + 5.0f, h, c) < smooth_axis(e, h, c)) mono = false;
        }
        CHECK(mono, "单调 (误差越大指令越大, 无反向)");

        // 夹取带与热参 (CLI 与热参共用同一份 smooth_clamp)
        CHECK(smooth_clamp(-1) == SMOOTH_MIN && smooth_clamp(0) == 0
              && smooth_clamp(101) == SMOOTH_MAX && smooth_clamp(999999) == SMOOTH_MAX,
              "smooth_clamp: [0, 100] 防误输入");
        CHECK(hotctl_apply("smooth", "25") && g_smooth.load() == 25,
              "热参 smooth=25 → 运行值 25");
        CHECK(hotctl_apply("smooth", "250") && g_smooth.load() == SMOOTH_MAX,
              "热参 smooth 越界 → 夹到 100");
        CHECK(!hotctl_apply("smooth", "x") && g_smooth.load() == SMOOTH_MAX,
              "热参 smooth 非数值 → 拒绝, 原值不动");
        g_smooth.store(0);
    }

    std::cout << "\n[9] 追踪超前: 绝对方向 / 速度饱和 / 永不越框\n";
    {
        CHECK(lead_offset_px(0, 100.0f, 0.5f) == 0.0f,
              "lead=0 → 0 (瞄准点不偏, 留在中心)");
        CHECK(std::fabs(lead_offset_px(5, 100.0f, 0.25f) - 5.0f) < 1e-4f,
              "5% × 100px @ 饱和速度 0.25 → 5px");
        CHECK(std::fabs(lead_offset_px(5, 100.0f, 0.125f) - 2.5f) < 1e-4f,
              "半个饱和速度 → 半个超前 (慢目标按比例)");
        CHECK(std::fabs(lead_offset_px(5, 100.0f, -0.25f) + 5.0f) < 1e-4f,
              "目标向左 → 超前取反 (绝对方向)");
        CHECK(std::fabs(lead_offset_px(5, 100.0f, 1.0f) - 5.0f) < 1e-4f,
              "超过饱和速度不再增大");
        CHECK(lead_offset_px(5, 100.0f, 0.0f) == 0.0f,
              "静止目标 → 0 (零附近连续, 无符号抖振)");
        // 永不越框 (最后一步夹取): 先正常算, 再把瞄准点的绝对位置夹进 [0, bbox_dim]。
        //   aim_frac 是瞄准点从**框顶**算的比例 (固件 -y 65 = 从脚 65% = 从顶 0.35)。
        CHECK(std::fabs(lead_clamped_axis_px(50, 100.0f, 1.0f, 0.5f) - 50.0f) < 1e-4f,
              "横向 50% → 瞄准点钉在框边, 不越框");
        CHECK(std::fabs(lead_clamped_axis_px(50, 220.0f, 1.0f, 0.65f) - 77.0f) < 1e-4f,
              "向下越界 → 钉在框下边 (下余量 35%·220 = 77px)");
        CHECK(std::fabs(lead_clamped_axis_px(50, 220.0f, -1.0f, 0.35f) + 77.0f) < 1e-4f,
              "向上越界 → 钉在框上边 (上余量 35%·220 = 77px)");
        CHECK(std::fabs(lead_clamped_axis_px(50, 220.0f, 1.0f, 0.35f) - 110.0f) < 1e-4f,
              "框内不触发夹取 (下余量 143px > 110)");
        CHECK(lead_clamp(-1) == LEAD_MIN && lead_clamp(51) == LEAD_MAX
              && lead_clamp(5) == 5, "lead_clamp: [0, 50] 防误输入");
        CHECK(hotctl_apply("lead", "5") && g_lead.load() == 5, "热参 lead=5 → 运行值 5");
        CHECK(hotctl_apply("lead", "99") && g_lead.load() == LEAD_MAX,
              "热参 lead 越界 → 夹到 50");
        CHECK(!hotctl_apply("lead", "x") && g_lead.load() == LEAD_MAX,
              "热参 lead 非数值 → 拒绝, 原值不动");
        g_lead.store(0);
    }

    std::cout << "\n[10] kf_iu 稳态不动点与弹道区积分清零\n";
    {
        double p_steady[3] = {};
        kfiu_steady_P(0.5, KFIU_DT0, p_steady);
        CHECK(p_steady[0] > 0.0 && p_steady[0] < 0.5 && p_steady[1] > 0.0 && p_steady[2] > 1e-12,
              "kfiu_steady_P 不动点落在合理正区间");

        reset_tick();
        g_max_v.store(2.0f);
        g_fov_radius.store(300.0f);
        g_spd_x.store(SPD_BASE); g_spd_y.store(SPD_BASE);
        arm_target(25.0f, 0.0f);
        const auto t_now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lk(g_target.mtx);
            g_target.t_pub = t_now;
        }
        uint8_t r[HID_REPORT_LEN] = {};
        r[1] = (uint8_t)(LEFT_KEY & 0xFF);
        g_aim_enabled.store(true);
        control_apply(120, r, 0, 0, t_now);
        CHECK(std::fabs(g_control_state.int_x) > 0.0f, "收敛区蓄积积分");

        {
            std::lock_guard<std::mutex> lk(g_target.mtx);
            g_target.px = 200.0f; // > brake_dist(100) + boundary(20)
            g_target.t_pub = shift_ms(t_now, 1.0);
        }
        std::fill(std::begin(r), std::end(r), 0);
        r[1] = (uint8_t)(LEFT_KEY & 0xFF);
        control_apply(120, r, 0, 0, shift_ms(t_now, 1.0));
        const int dx_bal = (int)(int16_t)(r[3] | (r[4] << 8));
        CHECK(g_control_state.int_x == 0.0f && g_control_state.int_y == 0.0f && dx_bal >= 1,
              "进入弹道区全速逼近并清零积分器");
    }

    std::cout << "\n[11] kf_iu: var_L 抑制 / 微调后坐力免疫 / 两帧 v_res 机动确认 / 惊讶门\n";
    {
        reset_tick();
        g_target.reset();
        const auto t0 = std::chrono::steady_clock::now();
        const float L_ms = 50.0f;

        EstimatorState est;
        for (int i = 0; i <= 120; ++i) {
            const auto ti = shift_ms(t0, (double)i);
            g_cmd_hist.add(ti, 0.015 * (double)i, 0.0);
        }
        estimator_step(est, shift_ms(t0, 120.0), true, 10.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        estimator_step(est, shift_ms(t0, 128.33), true, 14.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        CHECK(est.last_bl[0] > 5.0 && std::fabs(est.v[0]) < 0.25,
              "强自身加速下延迟带 var_L 阻断伪创新进入速度估计");

        EstimatorState est_step;
        g_target.reset();
        g_counts.clear();
        g_cmd_hist.clear();
        estimator_step(est_step, t0, true, 0.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        estimator_step(est_step, shift_ms(t0, 8.33), true, 10.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        estimator_step(est_step, shift_ms(t0, 16.67), true, 10.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        CHECK(std::fabs(est_step.v[0]) < 0.1 && g_target.int_clear_seq[0] == 0,
              "静态阶跃/单发后坐力 (0→10→10) 保持速度冷静且不清积分");

        EstimatorState est_m;
        g_target.reset();
        g_counts.clear();
        g_cmd_hist.clear();
        control_reset();
        g_control_state.int_x = -50.0f;
        estimator_step(est_m, t0, true, 0.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        estimator_step(est_m, shift_ms(t0, 8.33), true, 15.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        estimator_step(est_m, shift_ms(t0, 16.67), true, 30.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        CHECK(est_m.v[0] > 0.2 && g_target.int_clear_seq[0] > 0,
              "连续两帧同向机动 (0→15→30) 触发 two_frame + v_res 注入并递增清积分序号");
        uint8_t r[HID_REPORT_LEN] = {};
        r[1] = (uint8_t)(LEFT_KEY & 0xFF);
        g_aim_enabled.store(true);
        control_apply(120, r, 0, 0, shift_ms(t0, 17.0));
        CHECK(g_control_state.seen_clear_seq[0] == g_target.int_clear_seq[0],
              "控制拍同步消费 int_clear_seq 并清反向陈旧积分");

        estimator_step(est_m, shift_ms(t0, 25.0), true, 2.0f, 0.0f, 40.0f, 80.0f, L_ms, 2.0f, 120);
        CHECK(est_m.ff_sur[0] < 1.0, "反向 3σ 新息触发单帧惊讶门 ff_sur < 1");
    }

    std::cout << "\n[12] kf_iu 手柄模式 R_floor 不含 count 量化项\n";
    {
        reset_tick();
        g_target.reset();
        own_motion_ledger_set(true);
        const auto t0 = std::chrono::steady_clock::now();
        EstimatorState est_pad;
        estimator_step(est_pad, t0, true, 5.0f, 0.0f, 40.0f, 80.0f, 50.0f, 2.0f, 120);
        estimator_step(est_pad, shift_ms(t0, 8.33), true, 6.0f, 0.0f, 40.0f, 80.0f, 50.0f, 2.0f, 120);
        CHECK(own_motion_is_pad()
              && std::fabs(est_pad.R_est[0] - (double)(KFIU_NOISE_STD * KFIU_NOISE_STD)) < 1e-6,
              "pad 模式 R_floor 仅含标称检测噪声方差 (无 count 量化项)");
        estimator_step(est_pad, shift_ms(t0, 250.0), false, 0.0f, 0.0f, 0.0f, 0.0f, 50.0f, 2.0f, 120);
        const float cal_dt = estimator_step(est_pad, shift_ms(t0, 258.33), false, 0.0f, 0.0f, 0.0f, 0.0f, 50.0f, 2.0f, 120);
        CHECK(std::fabs(cal_dt - 8.33f) < 0.2f,
              "found=false (标定采集期) 返回真实帧间隔而非卡在 100ms");
        own_motion_ledger_set(false);
    }

    std::cout << (g_fail ? "FAILED\n" : "ALL PASS\n");
    return g_fail ? 1 : 0;
}
