"""实例管理: 单实例状态机 + 启动序列 + 日志环 + 孤儿认领。

启动序列与 game 脚本完全同构: jetson_clocks → setup_mouse.sh → bin/aimbot
(全量参数, -S 指向 profile 脚本使标定回写照旧落进脚本)。命令行的中段由脚本的
OUTPUT_MODE 决定 (hid: -D; pad/p5g: -M/-P/-T/--pad-dump), 延迟与四个倍率取本模式
那一槽 (脚本里三套输出各占一组) —— 与脚本同一条规则, 不引入第二个事实源。

权限: euid==0 (部署推荐形态: systemd root 服务) 时三步都直接执行; 否则给前两步加
sudo 前缀 (需 NOPASSWD), aimbot 本身仍以服务身份运行 —— 它要的 /dev/raw-gadget
权限由 setup_mouse.sh 每次 chmod 666 给出, /dev/input 则需要服务用户属于 input 组,
否则手柄/鼠标节点一律读不到。

状态机: stopped → starting → running → exited (→ stopped 由下次启动覆盖)。
异常退出 (非用户停止且退出码非 0) 置 abnormal, UI 横幅可查。
WebUI 自身重启时扫描 /proc 认领已存活的 aimbot (adopted, 日志不可见但可停止); 状态停在
stopped/exited 时也定期回看 (面板起来之后才跑起来的实例同样要被看见 —— 见 api.py 的 WS 心跳),
于是"存活实例"不会被页面显示成"已停止"而诱导双开, 【启动】也不会在没清场的情况下撞实例锁。
"""
import json
import os
import re
import shlex
import shutil
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

from . import discover

HANDSHAKE_RE = re.compile(r"热参数通道: 127\.0\.0\.1:(\d+)")
FPS_RE = re.compile(r"\[AI FPS\] (\d+) fps")
LAT_RE = re.compile(r"\[LAT\]\s+cap=([0-9.]+)\s+cpu=([0-9.]+)\s+infer=([0-9.]+)\s+total=([0-9.]+)\s+ms")
CALIB_RE = re.compile(r"\[标定\] L=([0-9.eE+-]+) ms")
# [SAVE] fire  (fire=12 det=3 auto=1 drop=0) — 每张截图一行, 计数是固件的累计值
SAVE_RE = re.compile(r"\[SAVE\]\s*\S+\s*\(fire=(\d+) det=(\d+) auto=(\d+)")
STATS_RE = re.compile(r"采集统计: fire=(\d+) det=(\d+) auto=(\d+)")
# 模型: YOLOv8/11 416x416 1类 — 启动时从固件控制台抓取, 不落存储
MODEL_RE = re.compile(r"模型:\s*(\S+)\s+(\d+)x(\d+)(?:\s+(\d+)类)?")
# 这几类高频/低信息行不推进页面日志流 (原始环里照存, /api/logs/current 下载仍是全量);
# [SAVE] 的信息改由截图卡片承载, [AI FPS] 由帧率卡片 + AI FPS 历史面板承载,
# [LAT] 由环路延迟分解卡片与顶栏芯片承载, 每 60s 一行的报告率观测 ([USB-HID]/[PAD-USB], 需 SSH 看控制台) 不进页面流
HIDDEN_IN_STREAM = ("[SAVE]", "[AI FPS]", "[LAT]", "[USB-HID]", "[PAD-USB]")
FPS_HIST_MAX = 720                     # 60s 一读 → 12h 会话覆盖

RUNNING_STATES = ("starting", "running", "stopping")

STEP_NAMES = ("jetson_clocks 频率锁定", "raw_gadget 鼠标通道", "aimbot 进程")

# stdout 走管道时 C++ 的 std::cout 是**块缓冲** (4KB 或进程退出才出): 页面就只能看到
# 走 stderr 的错误行, 正常行 (✅ 热参数通道 / 模型: / [AI FPS] / [热参]) 全都等到退出
# 才一次到达 —— 运行中的实例等于没有活日志。stdbuf -oL 把它改成行缓冲, 等价于手动
# SSH 时终端给的那一份 (tty 本来就是行缓冲), 于是日志随写随到。
# 缺 stdbuf 的极简系统上退回直接执行: 行为退化成"退出时才见日志", 但绝不因此起不来。
STDBUF = ("stdbuf", "-oL", "-eL")


def sudo_prefix():
    return [] if (hasattr(os, "geteuid") and os.geteuid() == 0) else ["sudo"]


def fmt_num(v):
    if isinstance(v, float) and float(v).is_integer():
        return str(int(v))
    return str(v)


def build_argv(root: Path, params: dict, script_path: Path) -> list:
    """拼装 aimbot 命令行 (与 game 脚本逐项同构)。

    输出模式决定中间那一段: hid 用 -D 选鼠标; pad/p5g 用 -M 选后端 + -P 选手柄 + -T
    触发阈值 (pad/p5g 展开一致, 只换 -M 的值), 外加可选的 --pad-dump。延迟与四个倍率
    取**本模式那一槽** (脚本里三套输出各占一组, 切模式就是整套换); 延迟缺值时省略 -l,
    固件按默认兜底。

    瞄准策略是两个全局值 (不按输出模式分槽): 开火期瞄准框 --smooth 与追踪超前
    --lead, 都随命令行显式给出 (0 = 关闭, 夹取带见固件 core/state.h); 脚本缺行时取
    PARAM_DEFS 的默认值, 参数页显示的值与运行值因此是同一个数。"""
    mode = str(params.get("output_mode") or "hid")
    if mode not in discover.OUTPUT_MODES:
        mode = "hid"
    # 缺项兜底一律取 discover.PARAM_DEFS 的默认值 —— 参数默认值只有一个定义点,
    #   面板命令行不会与参数页/脚本模板悄悄分叉 (parse_script_params 本来就会把每个键
    #   填成默认值, 这里只是让"没填"与"填了默认"落成同一个数)
    D = discover.PARAM_DEFS
    dflt = lambda k: D[k]["default"]
    slot = lambda a: params.get("%s_%s" % (mode, a), dflt("%s_%s" % (mode, a)))
    ft601 = str(params.get("capture_source") or "uvc") == "ft601"
    model = str(params.get("model") or "")
    model_abs = model if os.path.isabs(model) else str(root / model)
    argv = [str(root / "bin" / "aimbot"),
            "-m", model_abs,
            "-c", fmt_num(params.get("class_id", dflt("class_id"))),
            "-t", fmt_num(params.get("conf", dflt("conf"))),
            "-y", fmt_num(params.get("y_offset", dflt("y_offset"))),
            "-d", "ft601" if ft601 else str(params.get("cam_dev") or ""),
            "-f", fmt_num(params.get("cam_fps", dflt("cam_fps"))),
            "-x", fmt_num(params.get("max_speed", dflt("max_speed"))),
            "-S", str(script_path),
            # 拉枪速度倍率 (逐轴, 100 = 基线) — 与脚本同构地显式给出, 缺省即脚本值
            "--spd", "%d,%d" % (slot("spd_x"), slot("spd_y")),
            "--ads-spd", "%d,%d" % (slot("ads_spd_x"), slot("ads_spd_y")),
            "-k", str(params.get("aim_key", dflt("aim_key"))),
            "-a", "y" if params.get("aim_enabled", True) else "n",
            "-r", fmt_num(params.get("fov", dflt("fov"))),
            # 瞄准策略 (全局值, 0 = 关闭): 开火期死区高度 % / 追踪超前 %
            "--smooth", fmt_num(params.get("smooth", dflt("smooth"))),
            "--lead", fmt_num(params.get("lead", dflt("lead"))),
            "-v", "y" if params.get("preview") else "n"]
    # 本模式那一槽的延迟 = 本模式那条标定 VAR (hid → HID_L_EST, pad → PAD_L_EST,
    #   p5g → P5G_L_EST); 缺行缺值时省略 -l, 固件按默认兜底
    l_v = params.get(discover.mode_l_key(mode))
    if l_v is not None:
        argv += ["-l", fmt_num(l_v)]
    if mode in ("pad", "p5g", "rp"):
        argv += ["-M", mode, "-P", str(params.get("pad_keyword") or ""),
                 "-T", fmt_num(params.get("pad_trig_thr", 6.0))]
        if mode == "rp":
            argv += ["--rp-account", str(root / "run" / "rp-account")]
            if not params.get("rp_wired_only", True):
                argv.append("--rp-allow-wifi")
        if params.get("pad_dump"):
            argv.append("--pad-dump")
    else:
        argv += ["-D", str(params.get("mouse_keyword") or "")]
    if params.get("capture_enabled"):
        od = str(params.get("capture_dir") or "dataset")
        od_abs = od if os.path.isabs(od) else str(root / od)
        srcs = [name for name, key in (("fire", "cap_fire"), ("det", "cap_det"),
                                       ("auto", "cap_auto"))
                if params.get(key, True)]
        argv += ["-o", od_abs,
                 "-F", fmt_num(params.get("fire_ms", 800)),
                 "-A", fmt_num(params.get("auto_s", 10.0)),
                 "-C", fmt_num(params.get("cooldown_ms", 800)),
                 "-q", fmt_num(params.get("jpeg_q", 95)),
                 "-e", ",".join(srcs)]
    return argv


def cmd_string(argv: list) -> str:
    return " ".join(shlex.quote(a) for a in argv)


def wrapped_argv(argv: list) -> list:
    """行缓冲包装 (见 STDBUF 的理由); 命令本身不变 —— 包装只是给它一个行缓冲的 stdout。

    进程仍是同一个 pid 与同一个 exe (stdbuf 设置 LD_PRELOAD 后 exec 目标), 所以
    孤儿认领的 /proc/*/exe 精确匹配照旧成立。"""
    return list(STDBUF) + list(argv) if shutil.which(STDBUF[0]) else list(argv)


def find_aimbot_pids(bin_path: str) -> list:
    """/proc 扫描 exe==bin_path 的进程 (精确路径匹配, 覆盖 SSH 手跑实例)。

    两侧都先 realpath 再比: bin_path 由操作员填的部署根拼出来 (可能带符号链接段, 例如
    /home 指到别处), 而 /proc/<pid>/exe 读出来的是内核侧的真实路径 —— 只归一化一侧等于
    永不匹配, 于是认领与启动前的清场一起变成静默的空操作。"""
    want = os.path.realpath(bin_path)
    pids = []
    try:
        entries = list(Path("/proc").iterdir())
    except OSError:
        return pids
    for d in entries:
        if not d.name.isdigit():
            continue
        try:
            if os.path.realpath(str(d / "exe")) == want:
                pids.append(int(d.name))
        except OSError:
            continue
    return sorted(pids)


def aimbot_lock_free():
    """实例锁 /run/aimbot.lock 是否已无人持有 (None = 判不了, 如锁文件打不开)。

    锁由内核在持锁进程**彻底**退出时释放 —— 比 /proc 项消失更接近"独占资源空出来
    了": /proc 项在进程已死未收尸 (僵尸) 的状态下仍然存在, 而彼时锁早已释放。
    SIGTERM 之后等它, 等的就是"上一个实例真的可以被打扰"这件事本身。
    (fcntl 在函数内导入: 与 sudo_prefix 的 geteuid 守卫同一理由, 模块保持可移植。)"""
    import fcntl
    try:
        fd = os.open("/run/aimbot.lock", os.O_RDWR)
    except FileNotFoundError:
        return True                          # 锁文件不在 = 从未有实例取过锁
    except OSError:
        return None                          # 权限等: 判不了 (非 root 部署)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.flock(fd, fcntl.LOCK_UN)
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


def send_hot(port: int, wire: dict) -> None:
    """向固件热参通道发一条 UDP (fire-and-forget; 生效回执看日志 [热参] 行)。"""
    import socket
    payload = ";".join("%s=%s" % (k, v) for k, v in wire.items()).encode("utf-8")
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.sendto(payload, ("127.0.0.1", int(port)))
    finally:
        s.close()


class InstanceManager:
    def __init__(self, history_path: Path):
        self._hist_path = history_path
        self._lock = threading.RLock()      # 状态本身的锁 (快照/日志/字段; 微秒级)
        self._start_lock = threading.Lock()  # 串行整段启动序列 (含清场的等待), 见 start()
        self._log = deque(maxlen=5000)      # [(seq, line)]
        self._seq = 0
        self._proc = None
        self._user_stop = False
        self.state = "stopped"
        self.profile = None                 # 脚本 stem
        self.display_name = None
        self.pid = None
        self.started_at = None              # wall time (s)
        self.ended_at = None
        self.exit_code = None
        self.exit_signal = None
        self.abnormal = False
        self.adopted = False                # True = 非 WebUI 启动, 被认领
        self.error = None
        self.steps = []
        self.hot_capable = False
        self.hot_port = None
        self.fps = None
        self.fps_hist = []                  # 本次运行 [(ts, fps)]; 重新启动即清空 (会话历史)
        # 会话纪元: 每次清空读数历史 +1。前端与 WS 的增量游标都是单调的, 而清空让下标回到
        #   0 —— 纪元是"历史被换掉"这件事本身的可观测形式, WS 据此把本连接的游标归零 (见
        #   api.py 的 fps_ep), 否则重启后打开的页面拿不到新会话的读数。
        self.fps_epoch = 0
        self.cap_counts = None              # 本次运行截图累计 {"fire","det","auto"}; 来自 [SAVE]
        self.model_info = None              # 本次运行模型信息 {"arch","size","classes"}; 来自 "模型:" 行
        self.calib_live = None              # 运行中标定回执 {"s","l"}
        self.latency = None                 # 实时延迟分解 {"cap","cpu","infer","total"}; 来自 [LAT] 行
        self.history = self._load_history()

    # ---------- 日志 ----------

    def _append_log(self, line: str) -> None:
        with self._lock:
            self._seq += 1
            self._log.append((self._seq, line))

    def log_since(self, seq: int) -> list:
        with self._lock:
            return [(s, t) for (s, t) in self._log if s > seq
                    and not any(tag in t for tag in HIDDEN_IN_STREAM)]

    def fps_hist_since(self, idx: int) -> list:
        """第 idx 条之后的 FPS 读数 [[ts, fps], …], 供 WS 增量推送。"""
        with self._lock:
            return [[ts, v] for (ts, v) in self.fps_hist[idx:]]

    def log_all(self) -> str:
        with self._lock:
            return "\n".join(t for (_, t) in self._log)

    # ---------- 历史记录 ----------

    def _load_history(self) -> list:
        try:
            return json.loads(self._hist_path.read_text(encoding="utf-8"))[-20:]
        except (OSError, ValueError):
            return []

    def _push_history(self, entry: dict) -> None:
        self.history = (self.history + [entry])[-20:]
        try:
            self._hist_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._hist_path.with_suffix(".json.tmp")
            tmp.write_text(json.dumps(self.history, ensure_ascii=False, indent=1),
                           encoding="utf-8")
            tmp.replace(self._hist_path)
        except OSError:
            pass

    # ---------- 快照 ----------

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "state": self.state, "profile": self.profile,
                "display_name": self.display_name, "pid": self.pid,
                "started_at": self.started_at, "ended_at": self.ended_at,
                "exit_code": self.exit_code, "exit_signal": self.exit_signal,
                "abnormal": self.abnormal, "adopted": self.adopted,
                "error": self.error, "steps": [dict(s) for s in self.steps],
                "hot_capable": self.hot_capable, "hot_port": self.hot_port,
                "fps": self.fps, "calib_live": self.calib_live,
                "latency": dict(self.latency) if self.latency else None,
                "capture": dict(self.cap_counts) if self.cap_counts else None,
                "model_info": dict(self.model_info) if self.model_info else None,
                "fps_epoch": self.fps_epoch,
                "log_seq": self._seq,
            }

    # ---------- 启动 ----------

    def start(self, root: Path, profile: str, display_name: str,
              params: dict, script_path: Path):
        # 启动序列整段由 _start_lock 串行 (两次并发【启动】不交替), 而 _lock 只护状态本身:
        #   清场要等旧进程彻底退出 (最长 5s), 把它圈进 _lock 等于让同一段时间里每个 HTTP 请求、
        #   每条 WS 快照一起排队 —— 面板的响应性不该由别人进程的退出速度决定。
        with self._start_lock:
            with self._lock:
                stale = self.state if self.state in RUNNING_STATES else None
                self._user_stop = False     # 本次启动的窗口从这一拍开始: 窗口内到达的【停止】必须可见
            # 【启动】= 以新设置重启 = 保存 + 清场 + 拉起: 在跑的实例先停掉 —— 否则"按
            #   【启动】接管"只是一个不成立的提示。
            if stale:
                self._append_log("■ 已有实例在跑 (%s): 先停止, 再以新设置启动" % stale)
            # 清场不看面板自己认不认得这个实例: /proc 扫描没命中就立即返回, 命中了就必须先收掉。
            #   认领有窗口 (面板起来之后才在别处跑起来的实例), 漏掉它等于让新进程撞上实例锁、
            #   rc=1 退出, 页面只会报一句"异常退出"。
            self.kill_all(root)
            with self._lock:
                if self._user_stop:         # 清场期间到达的【停止】: 停止胜出, 不把实例又拉起来
                    self._proc = None
                    self.pid = None
                    return False, "启动期间收到【停止】: 本次启动已取消"
                bin_path = root / "bin" / "aimbot"
                if not bin_path.is_file():
                    return False, "bin/aimbot 不存在 —— 先在「模型与运维」页编译"
                model = params.get("model")
                if not model:
                    return False, "未选择模型 engine"
                model_abs = model if os.path.isabs(model) else str(root / model)
                if not Path(model_abs).is_file():
                    return False, "模型不存在: %s (先 convert 或重选)" % model
                argv = build_argv(root, params, script_path)
                # 清场后 state 落到 starting, 旧进程的 pump 线程收尾时按进程对象判别, 不会覆盖
                #   新状态 —— 句柄在这里注销, 它那份"还是不是我"的判据就此让位
                self._proc = None
                self.pid = None
                self.state = "starting"
                self.profile = profile
                self.display_name = display_name
                self.adopted = False
                self.error = None
                self.exit_code = None
                self.exit_signal = None
                self.abnormal = False
                self.ended_at = None
                self.started_at = None
                self.fps = None
                self.fps_hist = []          # 会话历史: 新的一次运行从空开始
                self.fps_epoch += 1         # 历史被换掉: 打开的页面的推进游标据此归零
                self.cap_counts = {"fire": 0, "det": 0, "auto": 0}
                self.model_info = None
                self.calib_live = None
                self.latency = None
                self.steps = [{"name": n, "status": "pending", "detail": "", "ms": 0}
                              for n in STEP_NAMES]
                self._append_log("════ 启动 %s (%s) ════" % (display_name, profile))
                self._append_log("$ " + cmd_string(wrapped_argv(argv)))
            threading.Thread(target=self._run, args=(root, argv), daemon=True).start()
        return True, ""

    def _run_step(self, cmd: list, timeout: int):
        try:
            p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               stdin=subprocess.DEVNULL, timeout=timeout)
            return p.returncode, (p.stdout or b"").decode("utf-8", "replace").strip()
        except FileNotFoundError:
            return 127, "命令未找到: %s" % cmd[-1]
        except subprocess.TimeoutExpired:
            return 124, "超时 (%ds)" % timeout
        except OSError as e:
            return 126, str(e)

    def _run(self, root: Path, argv: list) -> None:
        pre = sudo_prefix()
        # ① jetson_clocks —— 失败不阻断 (与脚本行为一致, 只警示)
        self.steps[0]["status"] = "running"
        t0 = time.time()
        if self._check_user_stop():
            return
        rc, out = self._run_step(pre + ["jetson_clocks"], 90)
        self.steps[0]["ms"] = int((time.time() - t0) * 1000)
        self.steps[0]["status"] = "ok" if rc == 0 else "warn"
        self.steps[0]["detail"] = out[-200:] if rc == 0 else ("jetson_clocks 失败 (rc=%s), 已跳过: %s" % (rc, out[-160:]))
        if rc != 0:
            self._append_log("⚠ jetson_clocks 失败 (rc=%s): %s" % (rc, out))
        # ② setup_mouse.sh —— 失败则中止 (UDC 未腾空/节点缺失时起进程必然失败)
        self.steps[1]["status"] = "running"
        t0 = time.time()
        if self._check_user_stop():
            return
        rc, out = self._run_step(pre + ["bash", str(root / "scripts" / "setup_mouse.sh")], 60)
        self.steps[1]["ms"] = int((time.time() - t0) * 1000)
        if rc != 0:
            self.steps[1]["status"] = "fail"
            self.steps[1]["detail"] = out[-200:]
            self._append_log("✗ setup_mouse.sh 失败 (rc=%s):\n%s" % (rc, out))
            return self._finish_error("setup_mouse.sh 失败 (rc=%s), 启动中止" % rc)
        self.steps[1]["status"] = "ok"
        self.steps[1]["detail"] = out[-160:]
        # ③ aimbot
        self._set_step(2, "running", "")
        if self._check_user_stop():
            return
        try:
            proc = subprocess.Popen(wrapped_argv(argv), stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, cwd=str(root))
        except OSError as e:
            self._set_step(2, "fail", str(e))
            return self._finish_error("无法启动 aimbot: %s" % e)
        with self._lock:
            self._proc = proc
            self.pid = proc.pid
            self.state = "running"
            self.started_at = time.time()
        self._append_log("✅ aimbot 已启动 (pid %d)" % proc.pid)
        threading.Thread(target=self._pump, args=(proc,), daemon=True).start()

    def _set_step(self, idx: int, status: str, detail: str) -> None:
        """补写启动序列第 idx 步的结论 (调用方已持锁)。

        steps 会被认领与停止两条收尾路径**整体换掉** (换成单元素表: 那时"启动的第 N 步"
        这个概念已经不存在), 而 _pump 的收尾与它们在时间上互斥、顺序却不保证 (停止的
        兜底收尾要等 1s)。所以这里按长度守卫 —— 收尾账目绝不能因为列表换了形状而抛异常:
        抛掉的是这次运行的退出码与历史, 也就是用户唯一能看到原因的地方。"""
        if 0 <= idx < len(self.steps):
            self.steps[idx]["status"] = status
            self.steps[idx]["detail"] = detail

    def _check_user_stop(self) -> bool:
        """启动序列中途被叫停 → 干净回退到 stopped。"""
        with self._lock:
            if not self._user_stop:
                return False
            self.state = "stopped"
            for s in self.steps:
                if s["status"] in ("pending", "running"):
                    s["status"] = "fail"
                    s["detail"] = "已被用户取消"
            self._append_log("■ 启动被用户取消")
            return True

    def _finish_error(self, msg: str) -> None:
        with self._lock:
            self.state = "exited"
            self.error = msg
            self.ended_at = time.time()
            self.abnormal = True
            self._set_step(2, "fail", msg)
            self._append_log("✗ " + msg)

    def _pump(self, proc: subprocess.Popen) -> None:
        """读子进程 stdout/stderr 合并流 → 日志环 + 状态解析 (握手/FPS/标定/截图计数)。"""
        for raw in iter(proc.stdout.readline, b""):
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            m = HANDSHAKE_RE.search(line)
            if m:
                self.hot_capable = True
                self.hot_port = int(m.group(1))
            m = FPS_RE.search(line)
            if m:
                self.fps = int(m.group(1))
                with self._lock:
                    self.fps_hist.append((time.time(), self.fps))
                    if len(self.fps_hist) > FPS_HIST_MAX:
                        del self.fps_hist[:len(self.fps_hist) - FPS_HIST_MAX]
            for m in (SAVE_RE.search(line), STATS_RE.search(line)):
                if m:
                    self.cap_counts = {"fire": int(m.group(1)),
                                       "det": int(m.group(2)), "auto": int(m.group(3))}
            m = MODEL_RE.search(line)
            if m:
                self.model_info = {"arch": m.group(1),
                                   "size": "%sx%s" % (m.group(2), m.group(3)),
                                   "classes": int(m.group(4)) if m.group(4) else None}
            m = CALIB_RE.search(line)
            if m:
                try:
                    self.calib_live = {"l": float(m.group(1))}
                except ValueError:
                    pass
            m = LAT_RE.search(line)
            if m:
                try:
                    self.latency = {
                        "cap": float(m.group(1)),
                        "cpu": float(m.group(2)),
                        "infer": float(m.group(3)),
                        "total": float(m.group(4)),
                    }
                except ValueError:
                    pass
            self._append_log(line)
        try:
            proc.stdout.close()
        except OSError:
            pass
        rc = proc.wait()
        with self._lock:
            if self._proc is not proc:
                return                       # 已被新的一次【启动】取代: 这次收尾不属当前实例
            self._proc = None
            self.pid = None
            self.ended_at = time.time()
            self.exit_code = rc if rc >= 0 else None
            self.exit_signal = -rc if rc < 0 else None
            self.state = "exited"
            self.abnormal = (not self._user_stop) and rc != 0
            duration = (self.ended_at - self.started_at) if self.started_at else 0
            if self._user_stop:
                self._set_step(2, "ok", "用户停止 (退出码 %s)" % rc)
            elif rc == 0:
                self._set_step(2, "ok", "正常退出")
            else:
                sig = (" (信号 %s)" % self.exit_signal) if self.exit_signal else ""
                self._set_step(2, "fail", "异常退出: rc=%s%s" % (rc, sig))
            self._push_history({
                "ts": self.ended_at, "profile": self.profile,
                "display_name": self.display_name,
                "exit_code": self.exit_code, "exit_signal": self.exit_signal,
                "abnormal": self.abnormal, "duration_s": round(duration, 1),
            })

    # ---------- 停止 ----------

    def stop(self, root: Path):
        """异步停止: 杀掉 aimbot 进程 (含认领/SSH 手跑的); 完成后状态经 pump 或兜底落定。"""
        with self._lock:
            if self.state not in RUNNING_STATES:
                return False, "实例未在运行"
            self._user_stop = True
            self.state = "stopping"
        threading.Thread(target=self._do_stop, args=(root,), daemon=True).start()
        return True, ""

    def _do_stop(self, root: Path) -> None:
        self.kill_all(root)
        # 认领实例没有 pump 线程, 收尾在这里落定; 自启实例由 pump 的 wait() 先到先落
        time.sleep(1.0)
        with self._lock:
            if self.state != "stopping":
                return
            self.state = "exited"
            self.ended_at = time.time()
            self.pid = None
            # 兜底收尾同时注销进程句柄: 于是 _pump 的收尾 (它判"句柄还是不是自己") 让位,
            #   两条收尾路径互斥 —— 否则 1s 之后才醒来的 _pump 会往已被换掉的 steps 上写账
            self._proc = None
            self.exit_code = None
            self.exit_signal = signal.SIGTERM
            self.abnormal = False
            self.steps = [{"name": "停止", "status": "ok",
                           "detail": "已停止 (认领实例, 无退出码)", "ms": 0}]
            self._append_log("■ 已停止 (认领实例)")
            self._push_history({
                "ts": self.ended_at, "profile": self.profile,
                "display_name": self.display_name,
                "exit_code": None, "exit_signal": signal.SIGTERM,
                "abnormal": False, "duration_s": None,
            })

    # ---------- 标定触发 ----------

    def request_calib(self, hot_port_default: int):
        """请求运行中的实例跑一轮标定: 热参 `padcalib=1` (固件一次消费即清, 进行中
        到达的请求记一行丢弃、绝不重入)。只发给本 WebUI 启动且固件支持热参的实例 ——
        认领实例不知道它读的是哪个脚本, 盲发一条请求等于替用户按下一个开关。"""
        inst = self.snapshot()
        if inst["state"] != "running":
            return False, "实例未在运行 —— 标定要在运行中触发"
        if inst["adopted"]:
            return False, "认领实例 (非本 WebUI 启动): 不盲发热参; 按【启动】接管后即可触发"
        if not inst["hot_capable"]:
            return False, "运行中的固件不支持热参数通道 (旧版), 重编译后启动即可"
        send_hot(inst["hot_port"] or hot_port_default, {"padcalib": "1"})
        return True, ""

    # ---------- 孤儿认领 ----------

    def adopt(self, root: Path, hot_port_default: int) -> bool:
        bin_path = str(root / "bin" / "aimbot")
        pids = find_aimbot_pids(bin_path)
        if not pids:
            return False
        info = discover.binary_info(root)
        with self._lock:
            self.state = "running"
            self.adopted = True
            self.profile = None
            self.display_name = None
            self.pid = pids[0]
            self.started_at = None
            self.error = None
            self.fps = None
            self.fps_hist = []              # 认领实例无日志: 上一会话的历史不再展示
            self.fps_epoch += 1             # 同上: 旧会话的读数从此不再存在
            self.cap_counts = None
            self.model_info = None
            self.latency = None
            self.hot_capable = bool(info.get("hot_capable"))
            self.hot_port = hot_port_default if self.hot_capable else None
            self.steps = [{"name": "孤儿认领", "status": "ok",
                           "detail": "发现已运行的 aimbot (pid %s, 非本 WebUI 启动): 日志不可见; "
                                     "按【启动】将以当前设置接管" % ",".join(map(str, pids)),
                           "ms": 0}]
            self._append_log("════ 认领已运行实例 pid %s (非本 WebUI 启动) ════" % ",".join(map(str, pids)))
        return True

    def kill_all(self, root: Path) -> int:
        """杀掉所有 aimbot 进程 (启动前清场)。返回杀掉的数量。

        SIGTERM 之后等的完成判据是**实例锁释放**而不是 /proc 项消失: 锁由内核在持锁
        进程彻底退出时释放, 而 /proc 项在"已死未收尸"的状态下仍在 —— 等后者会把早已
        交出资源的进程等满整个宽限再补一刀无意义的 SIGKILL。锁判不了时 (非 root 部署,
        锁文件打不开) 退回 /proc 判据。宽限 5s 后锁仍被占才升级 SIGKILL —— 固件自己
        的接管路径对同一场等待给 3s (core/proc_util.cu 的 INSTANCE_TERM_GRACE_MS:
        本库正常停机实测亚秒级, 3s 已是一个量级以上的余量), 面板是另一条路, 多给一档。"""
        bin_path = str(root / "bin" / "aimbot")
        pids = find_aimbot_pids(bin_path)
        if not pids:
            return 0
        self._append_log("清理在跑实例: pid %s" % ",".join(map(str, pids)))
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        deadline = time.time() + 5
        released = False
        while time.time() < deadline:
            lf = aimbot_lock_free()
            if lf or (lf is None and not [p for p in pids if Path("/proc/%d" % p).exists()]):
                released = True
                break
            time.sleep(0.2)
        if not released:
            for pid in pids:
                try:
                    if Path("/proc/%d" % pid).exists():
                        os.kill(pid, signal.SIGKILL)
                        self._append_log("pid %d SIGTERM 未退 (实例锁仍被占), 已 SIGKILL" % pid)
                except OSError:
                    pass
        return len(pids)
