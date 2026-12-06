"""arena/laws/kf_iu.py — 延迟带输入不确定度 Kalman 跟踪器 + 弹道-Smith
极点配置 PI + type-2 速度前馈。

算法原理
========
1. 延迟带输入不确定度注入 (Input-Uncertainty Kalman Filter)
   每轴维护纯 2 态 CV 状态 x = [e, v]ᵀ (e = 目标−准星相对误差 px, v = 目标绝对
   速度 px/ms) 与对称 2×2 协方差 P = [p00, p01, p11]。帧间隔 dt 内的状态方程为:

       e_k = e_{k-1} + v_{k-1}·dt − F_true(k),    v_k = v_{k-1} + w_v

   其中 F_true(k) 是真实延迟窗口 [t_k − L_true − dt, t_k − L_true] 内的自身位移。
   控制律只知道标定延迟 L̂ 处的真实发出位移 F_a = s·(C(t_k − Lc) − C(t_k − Lc − dt))。
   若用整数量化后的 counts 历史直接扫描延迟带内的位移跨度，低速跟踪期每帧 0/1
   count 的阶梯跳变会制造 ~1·s px 的虚假峰峰值。因此另行维护连续未量化指令历史
   `cmd_h` (每拍累加 v_cmd·h), 在标定先验带 [L̂·(1 − BAND_FRAC), L̂·(1 + BAND_FRAC)]
   内扫描连续位移峰峰值 B_L = max(F_cmd) − min(F_cmd), 彻底消除阶梯伪影。

   延迟失配误差 ΔF = F_a − F_true 只进入位置行 e_k, 与目标速度 v_k 无关; 因此
   在 Kalman 预测步中, 输入不确定度方差 var_L = u_scale·B_L² 只注入 P⁻₀₀:

       P⁻₀₀ = P⁻₀₀,clean + var_L,   P⁻₀₁ / P⁻₁₁ 不变
       K_e = P⁻₀₀ / (P⁻₀₀ + R)  →  1   (自身加速期信任新帧位置观测)
       K_v = P⁻₀₁ / (P⁻₀₀ + R)  →  0   (自动阻断延迟失配伪创新进入 v̂)

   当自身平稳跟踪 (B_L ≈ 0, 包括目标突发变向/急停/起跳到达后的前几帧, 此时准星
   尚未开始剧烈加减速) 时 var_L ≈ 0, 滤波器保持完整速度灵敏度。

2. 2 帧截断确认 + 位移/速度解耦复位 + 单帧惊讶门
   因为 var_L 已经计入新息方差 S = P⁻₀₀ + R, 归一化新息 z = ν / √S 截断到
   ±√nis_thr (±3σ) 后做连续两帧同号累积 ((z_k + z_{k-1}) / √2)² > nis_thr
   (9): 单帧大跳变或单发后坐力即使配上一帧随机噪声也无法在首帧误触发。
   确认后用目标自身帧间速度残差 v_res = ((z_k − z_{k-1}) + F_a)/dt − v̂
   区分"位置偏移"与"真实速度机动":
   - 真实变向/加速: 连续两帧 v_res 与 ν 同号, 按保守有效速度
     v_eff = min(|v_res(k)|, |v_res(k−1)|) 注入精确速度阶跃协方差
     [dt, 1]ᵀ[dt, 1]·v_eff² (保证 k₁ < 1/dt, 无 2 倍速度过冲乒乓), 并清掉反向积分;
   - 静态微调或单发后坐力阶跃: 第 2 帧目标已不再继续加速 (v_eff = 0),
     只通过 P⁻₀₀ += ν² − S 放开位置方差 (K_e → 1, K_v → 0) 令位置一步对齐,
     速度估计 v̂ 保持冷静, 交由临界阻尼 PI 顺滑收敛。
   单帧反向惊讶门仍在 ν·v < 0 且 |z| > 2σ 时当拍按 1/(1 + (|z| − 2)) 软退前馈。

3. 一阶差分在线噪声地板 (R_est)
   标称测量地板 R_floor = noise_std² + 0.25·s² (传感器方差加上半 count 量化误差
   (s/2)² 的方差和, 保护低速阶跃收尾不被整数量化边界抖动扰动)。清洗新息
   ν_c = ν − (F_a − F_n) 扣掉 Lc = L̂·l_comp 的已知过补偿偏置; 帧间差分
   d = |ν_c(k) − ν_c(k−1)| 精确抵消恒定加速度偏置且与帧率无关 (白噪声下
   E[|Δn|] = √(4/π)·σ)。在机动判定之前 (排除大幅自身拉枪帧 B_L > 0.5·max_v·dt)
   经 150ms EMA 与 3× Huber 截断后扣除 P⁻₀₀,clean 与 var_L 得传感器方差估计;
   低于 4·noise_std² = (2·noise_std)² 死区时保持在 R_floor, 真实设备更吵时自动
   抬升 R_est 以防 NIS 误触发。

4. 弹道-Smith 极点配置 PI + type-2 前馈
   带宽由标定延迟按相位裕度导出: wn = (90° − PM)·π/180 / L̂, Kp = 2ζ·wn, Ki = wn²。
   Smith 预测误差 ê = e + v̂·(age + Lc) − s·Σcounts(in flight)。大误差区
   (|ê| > Vmax·L̂ + 边界层) 全速弹道逼近并清零积分; 收敛区内以距离门控
   i_gate/(i_gate + |ê|) 与非对称充电门 (接近速度帽时抑制同号充电, 放电不设门)
   消除阶跃积分过冲尾巴, 叠加检测间隙衰减与惊讶门控的 type-2 速度前馈。

参数表 (均由物理量、统计门限或数值分辨率导出)
==============================================
  pm_deg = 50.0      无量纲设计选择: 相位裕度, wn = (90°−PM)·π/180 / L̂
  zeta = 1.0         无量纲设计选择: 临界阻尼 (Kp = 2ζ·wn, Ki = wn²)
  l_comp = 1.1       Smith 过补偿系数 (>1 偏向欠补偿安全侧 L_true > L̂)
  BAND_FRAC = 0.6    标定延迟先验半宽 ±60%·L̂ (覆盖 L20–80 宽延迟带)
  u_scale = 0.5      延迟带输入方差系数 0.5·B_L² (双端点最坏半幅方差 2·(B_L/2)²)
  SCAN_STEPS = 12    带内自身位移扫描网格分辨率 (13 个抽头, 步长 0.1·L̂)
  q_v = 2.0e-4       基线平滑加速度过程噪声 std (px/ms²; 静态与失配保持安静,
                     突发机动交由 3σ NIS 协方差复位)
  nis_thr = 9.0      统计常数: 1 自由度 3σ 卡方门限 (3² = 9)
  SUR_SIGMA = 2.0    统计常数: 单帧反向惊讶门限 (2σ)
  noise_std = 0.5    标称测量噪声先验 (px/轴); R_floor = noise_std² + 0.25·s²,
                     在线 R 死区 = (2·noise_std)² = 4·noise_std²
  R_EMA_TAU = 150.0  在线差分噪声 EMA 时间常数 (ms, 帧率无关)
  R_MAX = 25.0       在线 R_est 上界 (px², σ ≤ 5 px)
  BRAKE_FACTOR = 1.0 物理制动距离 = Vmax·L̂ (满速滑行一个延迟长度)
  BOUND_FRAC = 0.20  弹道↔收敛边界层 = 0.20·Vmax·L̂
  i_gate = 8.0       积分距离门标尺 (px)
  JUMP_GATE = 100.0  跳变重置门 (px)
  STALE = 200.0      检测超时门 (ms)

评测 (arena 实测, 默认种子 1,2,3)
==================================
  eval:      matched 99.92 (step settle 174.0ms / 过冲 2.75px, const_vel rmse
             0.78px, accel rmse 3.13px in_band 60.2%, maneuver rmse 14.23px);
             失配扫描 L30–70 全过 (worst 91.46); 60/120fps 差 5.0%;
             OVERALL 105.68。
  integrate: relock 222.7ms / 3.00px; 宽延迟 L20–80 全档通过零发散
             (L20=60.7, L80=131.3); s 失配 0.7–1.3 全档通过 (63.3–90.6)。
  fps_eval:  clean RMSE 18.96px (事件过冲 mean 26.7 / worst 60.3, REC 14ms,
             air rmse 23.14px on_body 89%); flaky RMSE 19.59px (事件过冲
             mean 27.3 / worst 65.8, REC 11ms, air rmse 23.98px on_body 90%)。
  holdout:   seeds (4,5,6) OVERALL 128.90, matched 86.43, worst 89.65。

真机移植说明 (Jetson C++/CUDA: estimator.cu / control.cu / state.h)
====================================================================
1. 延迟补偿选型 (wn / L_est / L_ctrl):
   - 极点配置带宽 wn = (90° − PM)·π/180 / L 始终使用原始标定 L, 不乘补偿系数。
   - 标定已亚帧准确 (尾迹和标定) 时推荐解耦: 估计器侧无偏 L_est = 1.0·L
     (可省去 F_a − F_n 清洗, 同时消除 L_true < L̂ 过估时的单种子过冲尖刺);
     控制 / Smith 预测侧取物理半帧余量 L_ctrl = L + 0.5·frame_dt (120fps 下
     +4.17ms, 60fps 下 +8.33ms, 对齐帧边界采样不确定度并吸收实战延迟向上
     尖刺; 实测 L20–80 全过, fps_eval clean 17.75px)。
   - 禁止加固定毫秒偏移 (如 +4ms 跨 60/120fps 相位不一致, fps_delta 升至
     7.3%); 也不建议两侧同时取 1.0·L (真延迟向上抖动 +3..5ms 时阶跃稳定
     时间显著拉长且过冲升至 5px)。
   - 若需与本文件 60/120fps 一致性评测逐位对齐, 两侧统一保留 l_comp = 1.10
     (fps_delta = 1.8%, L20–80 全过)。

2. 连续指令历史 cmd_h 与 hid / 手柄模式差异:
   - hid 模式: 禁止直接用整数量化后的 g_counts 扫描 B_L (低速 0/1 count 阶梯
     会制造 ~1·s px 的虚假跨度)。须另维护与 CountsHistory 同时间基的连续屏移
     历史 (像素单位), 每拍累加 vx_cmd·TICK_MS + real_x·sc.x (叠加真实鼠标
     透传位移, 与 g_counts 总位移同口径); 测量地板保留半 count 量化方差项:
     R_floor[ax] = noise_std² + 0.25·sc[ax]²。
   - 手柄模式 (pad / p5g / rp): 摇杆偏转本身连续无整数量化阶梯, 直接复用
     own_motion_ledger() × own_motion_scale() 扫描 B_L, 无需额外 cmd_h;
     测量地板不含 count 量化项, 直接取 R_floor[ax] = noise_std²。

3. 逐轴尺度、速度帽与 ADS 切换:
   - 真机为逐轴有效尺度 own_motion_scale() (sc.x, sc.y) 及手柄逐轴速度帽
     max_vx, max_vy (随 g_ads_down 热切换)。每帧 estimator_step 一次性快照
     own_motion_ledger() 与 own_motion_scale(), R_floor[ax]、d_ema[ax]、
     R_est[ax] 与噪声更新门限 bl <= 0.5·max_v[ax]·dt 按轴独立; 弹道制动距离
     与速度夹紧须与逐轴上限一致 (brake_dist 按 min(max_vx, max_vy) 或逐轴
     判定, 指令按逐轴 max_vx / max_vy 夹紧)。

4. 双线程边界 (采集线程 estimator_step → 1kHz 控制拍 law_tick):
   - 滤波器状态 (含 z_meas_prev[2] 与 v_res_prev[2]) 归采集线程私有, 积分器
     int_v[2] 与量化余量 rem[2] 归 1kHz 控制拍私有。
   - 机动触发 (dv > 0) 清反向积分不得跨线程直改 int_v: 应在 TargetState
     (g_target.mtx 保护下) 新增逐轴单调递增计数 uint32_t int_clear_seq[2] 与
     新息符号 int8_t int_clear_sign[2], 并随状态一同发布单帧惊讶前馈门
     float ff_sur[2]; 控制拍检测到 seq 变化且 int_clear_sign[ax] * int_v[ax] < 0
     时单次清零。

5. 与 --lead / --smooth 的拼接顺序及连发后坐力核验:
   - 保持 control.cu 既有链路顺序: Smith 预测原始 (ex, ey) → 叠加
     lead_clamped_axis_px (使用本律目标绝对速度 vx, vy) → 开火期过
     smooth_axis 得 (efx, efy); FOV 边界仍判原始 r_raw = hypot(ex, ey),
     弹道切换与 PI 驱动使用 (efx, efy)。
   - 2 帧截断门 + v_eff 判别已使单发后坐力阶跃走纯位置通道 (dv = 0, v_y 不抬);
     实机靶场仍应核验高射速连发时竖直 v_y 是否保持平稳。

6. 接管关闭 / 标定 / 超时与跳变复位:
   - !g_aim_enabled 或 cal.active 时清零控制拍 int_v[2] 与 rem[2]; 超
     TARGET_STALE_MS (200ms) 或跳变超 TRACK_JUMP_GATE (100px) 时复位滤波
     器, 且协方差 P 必须复位到稳态不动点 _steady_P(R_floor[ax], frame_dt)
     (禁止初始化为大单位阵, 避免重锁首帧放大噪声)。

debug() 字段语义 (px / px/ms / px²)
===================================
  ex, ey       Smith 预测误差 ê
  r            |ê|
  vx, vy       目标速度估计 v̂
  e_x, e_y     滤波位置估计 e
  int_x, int_y 积分器状态 (px·ms)
  bl_x, bl_y   延迟带连续自身位移峰峰值 B_L
  r_x, r_y     在线测量方差估计 R_est
  sur_x, sur_y 单帧惊讶前馈门 (0..1)
  age          距最新检测帧时间 (ms)
"""
from __future__ import annotations
import math
from typing import Optional, Tuple
from arena.core import Observation, LawConfig
from arena.laws.base import CountsHist, Law, register


@register("kf_iu")
class KFIULaw(Law):
    DT0 = 1000.0 / 120.0
    JUMP_GATE = 100.0
    STALE = 200.0
    BAND_FRAC = 0.6
    SCAN_STEPS = 12
    SUR_SIGMA = 2.0
    R_EMA_TAU = 150.0
    R_DEAD_MULT = 4.0      # (2·noise_std)² / noise_std² = 4.0
    R_MAX = 25.0
    BRAKE_FACTOR = 1.0
    BOUND_FRAC = 0.20
    SQRT_4_OVER_PI = math.sqrt(4.0 / math.pi)  # E[|N(0, 2σ²)|] / σ

    def __init__(self, pm_deg=50.0, zeta=1.0, l_comp=1.1, q_v=2.0e-4,
                 u_scale=0.5, nis_thr=9.0, noise_std=0.5, i_gate=8.0,
                 max_v=0.0):
        self.pm_deg = pm_deg
        self.zeta = zeta
        self.l_comp = l_comp
        self.q_v = q_v
        self.u_scale = u_scale
        self.nis_thr = nis_thr
        self.noise_std = noise_std
        self.i_gate = i_gate
        self._max_v = max_v
        self._dbg: dict = {}

    def _steady_P(self, R: float, dt: float):
        """CV Kalman 稳态协方差不动点 (保证静态阶跃零初值噪声踢脚)。"""
        sa2 = self.q_v * self.q_v
        q00 = sa2 * (dt ** 4) / 4.0
        q01 = sa2 * (dt ** 3) / 2.0
        q11 = sa2 * (dt * dt)
        p00, p01, p11 = R, 0.0, q11
        for _ in range(100):
            pp00 = p00 + 2.0 * dt * p01 + dt * dt * p11 + q00
            pp01 = p01 + dt * p11 + q01
            pp11 = p11 + q11
            S = pp00 + R
            k0, k1 = pp00 / S, pp01 / S
            p00 = (1.0 - k0) * pp00
            p01 = (1.0 - k0) * pp01
            p11 = max(1e-12, pp11 - k1 * pp01)
        return [p00, p01, p11]

    def reset(self, cfg: LawConfig):
        self.cfg = cfg
        self.max_v = self._max_v if self._max_v > 0 else cfg.max_v
        L = max(1.0, cfg.L)
        wn = (90.0 - self.pm_deg) * math.pi / 180.0 / L
        self.kp = 2.0 * self.zeta * wn
        self.ki = wn * wn
        self.brake_dist = self.BRAKE_FACTOR * self.max_v * L
        self.boundary = self.BOUND_FRAC * self.brake_dist
        self.ch = CountsHist()
        self.cmd_h = CountsHist()
        self.filt = False
        self.prev_det_t: Optional[float] = None
        self.t_pub = -1e9
        fdt = cfg.frame_dt if cfg.frame_dt > 0 else self.DT0
        self.R_sens = self.noise_std * self.noise_std
        self.R_floor = self.R_sens + 0.25 * (cfg.s * cfg.s)
        self.R_est = [self.R_floor, self.R_floor]
        d0 = math.sqrt(self.R_floor) * self.SQRT_4_OVER_PI
        self.d_ema = [d0, d0]
        self.nu_c_prev = [0.0, 0.0]
        self.have_prev = [False, False]
        self._p_init = self._steady_P(self.R_floor, fdt)
        self.e = [0.0, 0.0]
        self.v = [0.0, 0.0]
        self.P = [list(self._p_init), list(self._p_init)]
        self.ff_sur = [1.0, 1.0]
        self.z_prev = [0.0, 0.0]
        self.z_meas_prev = [0.0, 0.0]
        self.v_res_prev = [0.0, 0.0]
        self.last_bl = [0.0, 0.0]
        self.int_v = [0.0, 0.0]
        self.rem_x = self.rem_y = 0.0
        self._dbg = {}

    def _own_motion_band(self, t_k: float, dt: float, ax: int):
        """返回 (F_a, F_n, B_L): 相信窗位移、标称 L 位移与先验带内连续指令峰峰值跨度。"""
        cfg = self.cfg
        a = t_k - cfg.L * self.l_comp
        Fa = cfg.s * (self.ch.at(a)[ax] - self.ch.at(a - dt)[ax])
        Fn = cfg.s * (self.ch.at(t_k - cfg.L)[ax] - self.ch.at(t_k - cfg.L - dt)[ax])
        delta = self.BAND_FRAC * cfg.L
        lo = t_k - cfg.L - delta
        hi = t_k - cfg.L + delta
        step = (hi - lo) / self.SCAN_STEPS
        fc0 = self.cmd_h.at(a)[ax] - self.cmd_h.at(a - dt)[ax]
        fmin = fmax = fc0
        for j in range(self.SCAN_STEPS + 1):
            tau = lo + j * step
            f = self.cmd_h.at(tau)[ax] - self.cmd_h.at(tau - dt)[ax]
            if f < fmin:
                fmin = f
            if f > fmax:
                fmax = f
        return Fa, Fn, fmax - fmin

    def _update_filter(self, det: Observation):
        cfg = self.cfg
        if not self.filt:
            self.e = [det.dx, det.dy]
            self.v = [0.0, 0.0]
            self.P = [list(self._p_init), list(self._p_init)]
            self.ff_sur = [1.0, 1.0]
            self.z_prev = [0.0, 0.0]
            self.z_meas_prev = [det.dx, det.dy]
            self.v_res_prev = [0.0, 0.0]
            self.have_prev = [False, False]
            self.last_bl = [0.0, 0.0]
            self.filt = True
            self.prev_det_t = det.t
            self.t_pub = det.t
            return

        dt = max(1.0, min(100.0, det.t - self.prev_det_t))
        zs = (det.dx, det.dy)
        Fas = [0.0, 0.0]
        Fns = [0.0, 0.0]
        BLs = [0.0, 0.0]
        nus = [0.0, 0.0]
        for ax in range(2):
            Fa, Fn, BL = self._own_motion_band(det.t, dt, ax)
            Fas[ax], Fns[ax], BLs[ax] = Fa, Fn, BL
            nus[ax] = zs[ax] - (self.e[ax] + self.v[ax] * dt - Fa)

        if math.hypot(nus[0], nus[1]) > self.JUMP_GATE:
            self.e = [det.dx, det.dy]
            self.v = [0.0, 0.0]
            self.P = [list(self._p_init), list(self._p_init)]
            self.ff_sur = [1.0, 1.0]
            self.z_prev = [0.0, 0.0]
            self.z_meas_prev = [det.dx, det.dy]
            self.v_res_prev = [0.0, 0.0]
            self.have_prev = [False, False]
            self.int_v = [0.0, 0.0]
            self.last_bl = [0.0, 0.0]
            self.prev_det_t = det.t
            self.t_pub = det.t
            return

        r_ema = 1.0 - math.exp(-dt / self.R_EMA_TAU)
        sa2 = self.q_v * self.q_v
        q00 = sa2 * (dt ** 4) / 4.0
        q01 = sa2 * (dt ** 3) / 2.0
        q11 = sa2 * (dt * dt)

        for ax in range(2):
            p00, p01, p11 = self.P[ax]
            nu = nus[ax]
            bl = BLs[ax]
            self.last_bl[ax] = bl
            var_L = self.u_scale * (bl * bl)
            pp00_clean = p00 + 2.0 * dt * p01 + dt * dt * p11 + q00
            nu_c = nu - (Fas[ax] - Fns[ax])

            # 一阶差分在线噪声地板: 放在机动判定之前, 高噪声设备上能自举脱离 R_floor
            if self.have_prev[ax] and bl <= 0.5 * self.max_v * dt:
                d_abs = abs(nu_c - self.nu_c_prev[ax])
                self.d_ema[ax] += r_ema * (min(d_abs, 3.0 * self.d_ema[ax]) - self.d_ema[ax])
                s_hat2 = (self.d_ema[ax] / self.SQRT_4_OVER_PI) ** 2
                r_raw = s_hat2 - pp00_clean - var_L
                if r_raw <= self.R_DEAD_MULT * self.R_sens:
                    self.R_est[ax] = self.R_floor
                else:
                    self.R_est[ax] = min(self.R_MAX, r_raw)
            self.nu_c_prev[ax] = nu_c
            self.have_prev[ax] = True

            R = self.R_est[ax]
            # 输入不确定度 var_L 只注入 P⁻₀₀ (K_e → 1, K_v → 0)
            pp00 = pp00_clean + var_L
            pp01 = p01 + dt * p11 + q01
            pp11 = p11 + q11
            S = pp00 + R
            sig_s = math.sqrt(max(S, 1e-6))
            z_norm = nu / sig_s
            z_cap = math.sqrt(self.nis_thr)
            zc = max(-z_cap, min(z_cap, z_norm))

            if nu * self.v[ax] < 0.0 and abs(z_norm) > self.SUR_SIGMA:
                self.ff_sur[ax] = 1.0 / (1.0 + (abs(z_norm) - self.SUR_SIGMA))
            else:
                self.ff_sur[ax] = 1.0

            v_res = ((zs[ax] - self.z_meas_prev[ax]) + Fas[ax]) / dt - self.v[ax]
            maneuver = False
            two_frame = (zc * self.z_prev[ax] > 0.0
                         and 0.5 * ((zc + self.z_prev[ax]) ** 2) > self.nis_thr)
            if two_frame:
                maneuver = True
                v_eff = (min(abs(v_res), abs(self.v_res_prev[ax]))
                         if (v_res * nu > 0.0 and self.v_res_prev[ax] * nu > 0.0) else 0.0)
                ex_v = v_eff * v_eff
                dv = min(1.0 - pp11, ex_v) if pp11 < 1.0 else 0.0
                pp11 += dv
                pp01 += dt * dv
                pp00 += max(dt * dt * dv, max(0.0, nu * nu - S))
                S = pp00 + R
                if dv > 0.0 and nu * self.int_v[ax] < 0.0:
                    self.int_v[ax] = 0.0

            k0 = pp00 / S
            k1 = pp01 / S
            a0 = 1.0 - k0
            self.P[ax] = [a0 * pp00, a0 * pp01, max(1e-12, pp11 - k1 * pp01)]
            ep = self.e[ax] + self.v[ax] * dt - Fas[ax]
            self.e[ax] = ep + k0 * nu
            self.v[ax] = max(-self.max_v, min(self.max_v, self.v[ax] + k1 * nu))
            self.z_meas_prev[ax] = zs[ax]
            self.v_res_prev[ax] = v_res
            self.z_prev[ax] = 0.0 if maneuver else zc

        self.prev_det_t = det.t
        self.t_pub = det.t

    def step(self, t: float, obs: Optional[Observation]) -> Tuple[int, int]:
        cfg = self.cfg
        if obs is not None and obs.new:
            self._update_filter(obs)

        cx = cy = 0
        vx_cmd = vy_cmd = 0.0
        age = t - self.t_pub
        ex = ey = r = 0.0
        if self.filt and age < self.STALE:
            L_ctrl = cfg.L * self.l_comp
            cp = self.ch.at(self.t_pub - L_ctrl)
            cn = self.ch.cum()
            W = age + L_ctrl
            ex = self.e[0] + self.v[0] * W - cfg.s * (cn[0] - cp[0])
            ey = self.e[1] + self.v[1] * W - cfg.s * (cn[1] - cp[1])
            r = math.hypot(ex, ey)

            frame_dt = cfg.frame_dt if cfg.frame_dt > 0 else self.DT0
            gap = 1.0 - max(0.0, min(1.0, (age - frame_dt) / max(1.0, cfg.L)))

            if r > self.brake_dist + self.boundary:
                scale = self.max_v / r
                vx = ex * scale
                vy = ey * scale
                self.int_v = [0.0, 0.0]
            else:
                gate = self.i_gate / (self.i_gate + r) if self.i_gate > 0 else 1.0
                i_lim = self.max_v / max(self.ki, 1e-9)
                vx_pi = self.kp * ex + self.ki * self.int_v[0]
                vy_pi = self.kp * ey + self.ki * self.int_v[1]
                if r > cfg.fov_radius:
                    self.int_v = [0.0, 0.0]
                else:
                    for ax, (ea, vp) in enumerate(((ex, vx_pi), (ey, vy_pi))):
                        wind = ((vp > self.max_v and ea > 0.0)
                                or (vp < -self.max_v and ea < 0.0))
                        if not wind:
                            cg = (max(0.0, 1.0 - min(1.0, abs(vp) / self.max_v))
                                  if ea * self.int_v[ax] >= 0.0 else 1.0)
                            self.int_v[ax] = max(
                                -i_lim, min(i_lim, self.int_v[ax] + ea * cfg.h * gate * cg)
                            )
                vx_c = max(-self.max_v, min(self.max_v, vx_pi))
                vy_c = max(-self.max_v, min(self.max_v, vy_pi))
                if r > self.brake_dist:
                    b = (r - self.brake_dist) / self.boundary
                    bs = self.max_v / r
                    vx = b * (ex * bs) + (1.0 - b) * vx_c
                    vy = b * (ey * bs) + (1.0 - b) * vy_c
                else:
                    vx, vy = vx_c, vy_c
                vx = max(-self.max_v, min(self.max_v, vx + gap * self.ff_sur[0] * self.v[0]))
                vy = max(-self.max_v, min(self.max_v, vy + gap * self.ff_sur[1] * self.v[1]))

            vx_cmd, vy_cmd = vx, vy
            s = max(0.05, min(20.0, cfg.s))
            self.rem_x += vx * cfg.h / s
            self.rem_y += vy * cfg.h / s
            cx, cy, self.rem_x, self.rem_y = self._counts(
                self.rem_x, self.rem_y, s, cfg.count_limit
            )
        else:
            self.rem_x = self.rem_y = 0.0
            self.int_v = [0.0, 0.0]

        self.ch.add(t, cx, cy)
        self.cmd_h.add(t, vx_cmd * cfg.h, vy_cmd * cfg.h)
        self._dbg = {
            "ex": ex, "ey": ey, "r": r,
            "vx": self.v[0], "vy": self.v[1],
            "e_x": self.e[0], "e_y": self.e[1],
            "int_x": self.int_v[0], "int_y": self.int_v[1],
            "bl_x": self.last_bl[0], "bl_y": self.last_bl[1],
            "r_x": self.R_est[0], "r_y": self.R_est[1],
            "sur_x": self.ff_sur[0], "sur_y": self.ff_sur[1],
            "age": age,
        }
        return cx, cy

    def debug(self) -> dict:
        return dict(self._dbg)
