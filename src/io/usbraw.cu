// ============================================================================
//  usbraw.cu — usbraw.h 的实现: UDC 实例名与 gadget 名发现, raw_gadget ioctl 会话
//    (INIT → RUN → VBUS_DRAW), ep0 标准请求表 (控制线程), 中断 IN 发送线程与
//    中断 OUT 收取线程。
//
//  UDC 被占 (INIT/RUN 的 EBUSY) 时点名占用者: configfs 的遗留实例是脚本的事, 持有
//    /dev/raw-gadget 的进程由 report_udc_holders() 从 /proc 里列出来 (pid + 命令行);
//    两处都查无时是死会话的内核残绑定, 报文里直接给出解绑/绑回 UDC 平台驱动的恢复
//    命令 (三种占用的口径见 AGENTS.md 板端事实与该函数注释)。
//
//  阻塞收尾: stop() 置 stopping、唤醒三个线程、close fd — close 即解绑 UDC
//    (内核 raw_gadget 驱动 raw_release → usb_gadget_unregister_driver →
//    driver.disconnect)。唤醒信号见下文 "端点 ioctl 的唤醒信号": 在途 ioctl
//    持有文件引用, 只 close 无法驱动 release, 必须先把阻塞线程叫回来。
//  SETUP 应答路由 (内核 raw_gadget 驱动 gadget_setup 的记账语义): (IN 且
//    wLength>0) 经 EP0_WRITE 送数据; OUT 方向或 wLength=0 的一律经 EP0_READ
//    收尾数据/状态阶段 (对纯状态阶段即零长度收尾) — 用 EP0_WRITE 会报
//    wrong direction。
// ============================================================================

#include "io/usbraw.h"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/hid.h>                 // HID_DT_REPORT (类 GET_DESCRIPTOR 的类型值)
#include <linux/usb/raw_gadget.h>

#include "core/proc_util.h"
#include "core/state.h"

// ioctl 数据缓冲: uapi 的 data[] 是柔性数组成员, 不能作为 struct 的中间成员
//   (C++ 非法) — 就地对齐缓冲 + 头指针重解释, 内核按 ptr + sizeof(头) 取数据;
//   头字段逐个显式赋值, 头后缓冲由内核回填 (事件) 或由 memcpy 填充 (发送)。
//   CONTROL 事件只携带 8B usb_ctrlrequest, 故事件缓冲尾部取其大小。
struct alignas(8) RawEventBuf {
    uint8_t buf[sizeof(usb_raw_event) + sizeof(usb_ctrlrequest)];
    usb_raw_event* ev() { return reinterpret_cast<usb_raw_event*>(buf); }
};
struct alignas(8) RawIoBuf {
    uint8_t buf[sizeof(usb_raw_ep_io) + USBRAW_DESC_MAX];
    usb_raw_ep_io* io() { return reinterpret_cast<usb_raw_ep_io*>(buf); }
    // data[] 的实体 — 经 cast 指针访问柔性成员会让 fortify 的对象大小推断
    //   失真 (__memcpy_chk 误判 abort), 写入一律走 buf 内偏移
    uint8_t* payload() { return buf + sizeof(usb_raw_ep_io); }
};

// ---- 墙钟常数 --------------------------------------------------------------
// 统计窗口 60s: 报告率是稳态运维观测量, 秒级无增量信息, 与固件的 [AI FPS] 同一
//   节奏 (60s 一行); 该行在 webui 的日志流里被隐藏 (proc.HIDDEN_IN_STREAM),
//   需要时 SSH 看控制台。窗内出现 >100ms 空档视为流中断 (断链/挂起, 该间隔不是
//   主机服务周期) 并重开窗口; 收尾等待 100ms 是"读线程从被唤醒到 ioctl 返回"的
//   充裕上限。
const double RATE_PRINT_MS  = 60000.0;
const double RATE_GAP_MS    = 100.0;
const int    OUT_RETIRE_WAIT_MS = 100;
const int    OUT_ENABLE_TRIES   = 3;

// ---- UDC 名字发现 ----------------------------------------------------------
// 两个名字都来自 sysfs, 而且是两个不同的字符串:
//   device_name = /sys/class/udc 下首个实例的目录名 —— 内核按它择 UDC, 名字必须精确,
//     截断即拒绝 (raw_gadget 没有 "空名 = 任意 UDC" 的通配);
//   driver_name = 该实例 uevent 里的 USB_UDC_NAME —— 内核寻址 UDC 用的 gadget 名。
// 后者不能从父设备的 driver 链接去推: 平台驱动名与 gadget 名并非同一字符串
//   (dwc3 与 dwc3-gadget), 拿平台驱动名绑定会被内核拒绝 (实测 RUN 返回 EBUSY),
//   而 uevent 里导出的正是内核自己要的那个名字。导出缺 USB_UDC_NAME 时退回平台驱动名。
static std::string udc_uevent_name(const std::string& inst) {
    std::ifstream ue("/sys/class/udc/" + inst + "/uevent");
    std::string line;
    const std::string key = "USB_UDC_NAME=";
    while (std::getline(ue, line))
        if (line.compare(0, key.size(), key) == 0) return line.substr(key.size());
    return "";
}

static std::string udc_pdev_driver(const std::string& inst) {
    char resolved[PATH_MAX];
    if (!realpath(("/sys/class/udc/" + inst).c_str(), resolved)) return "";
    std::string p = resolved;                         // .../<pdev>/udc/<inst>
    size_t slash = p.rfind('/');
    if (slash == std::string::npos) return "";
    p.resize(slash);                                  // .../<pdev>/udc
    slash = p.rfind('/');
    if (slash == std::string::npos) return "";
    p.resize(slash);                                  // .../<pdev>
    p += "/driver";
    char link[PATH_MAX];
    ssize_t n = readlink(p.c_str(), link, sizeof(link) - 1);
    if (n < 0) return "";
    link[n] = '\0';
    const char* drv = strrchr(link, '/');
    return drv ? drv + 1 : link;
}

static bool discover_udc(struct usb_raw_init* init) {
    DIR* d = opendir("/sys/class/udc");
    if (!d) return false;
    struct dirent* de;
    while ((de = readdir(d)) && de->d_name[0] == '.')
        ;
    std::string inst = de ? de->d_name : "";
    closedir(d);
    if (inst.empty() || inst.size() >= UDC_NAME_LENGTH_MAX) return false;

    std::string drv = udc_uevent_name(inst);
    if (drv.empty()) drv = udc_pdev_driver(inst);
    if (drv.empty() || drv.size() >= UDC_NAME_LENGTH_MAX) return false;

    memset(init->driver_name, 0, UDC_NAME_LENGTH_MAX);
    memset(init->device_name, 0, UDC_NAME_LENGTH_MAX);
    memcpy(init->driver_name, drv.c_str(), drv.size());
    memcpy(init->device_name, inst.c_str(), inst.size());
    return true;
}

// ---- 端点 ioctl 的唤醒信号 -------------------------------------------------
// 内核侧端点与 ep0 的阻塞等待都是 interruptible 的 (raw_gadget 的
//   wait_for_completion_interruptible / down_interruptible), 被中断时驱动返回
//   -EINTR — 于是 "空操作处理器 + pthread_kill" 就是把阻塞在 ioctl 里的线程叫
//   回来的手段: 在途 ioctl 持有文件引用, 只 close 无法驱动 raw_release
//   (release 被推迟到在途 ioctl 返回之后), 停机必须把线程一一叫回来。
static void wake_noop(int) {}
static void install_wake_handler() {
    static std::once_flag once;
    std::call_once(once, [] {
        struct sigaction sa{};
        sa.sa_handler = wake_noop;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGUSR1, &sa, nullptr);
    });
}
static void wake_blocked_io(std::thread& t) {
    if (t.joinable()) pthread_kill(t.native_handle(), SIGUSR1);
}

// ---- ep0 应答手段 ----------------------------------------------------------
// IN 数据阶段: 按 wLength 截断发送 (主机先读 9B 配置头再读全长, 截断必须生效 —
//   USB 2.0 §9.4.3: 实发 = min(wLength, 描述符长度))。阻塞至状态阶段完成。
static bool ep0_send_data(int fd, const uint8_t* data, int len, int wLength) {
    RawIoBuf b;
    b.io()->ep = 0;
    b.io()->flags = 0;
    if (len > wLength) len = wLength;
    b.io()->length = len;
    if (len > 0) memcpy(b.payload(), data, len);
    return ioctl(fd, USB_RAW_IOCTL_EP0_WRITE, b.io()) >= 0;
}

// SETUP 应答路由 (方向记账见文件头): 截断与 OUT 收尾都收拢在这一处。
static bool ep0_reply(int fd, const usb_ctrlrequest& c, const uint8_t* data, int len) {
    if ((c.bRequestType & USB_DIR_IN) && c.wLength)
        return ep0_send_data(fd, data, len, c.wLength);
    RawIoBuf b;                                       // OUT / 纯状态阶段: 收尾, 数据无消费方
    b.io()->ep = 0;
    b.io()->flags = 0;
    b.io()->length = c.wLength < (int)USBRAW_DESC_MAX ? c.wLength : (int)USBRAW_DESC_MAX;
    return ioctl(fd, USB_RAW_IOCTL_EP0_READ, b.io()) >= 0;
}

// 字符串描述符: bLength/bDescriptorType 头 + UTF-16LE 正文 — 表内串均为 ASCII
//   (码点 <0x80 与 UTF-16LE 一一对应); index 0 = LANGID 包 (0x0409 美式英语,
//   设备唯一语言); 表外 index → STALL (规范允许)。
static bool ep0_send_string(UsbRawSession& s, int index, int wLength) {
    if (index == 0) {
        static const uint8_t langid[4] = { 4, USB_DT_STRING, 0x09, 0x04 };
        return ep0_send_data(s.fd, langid, 4, wLength);
    }
    for (int i = 0; i < s.dev->string_count; ++i) {
        if (s.dev->strings[i].index != index) continue;
        const char* u = s.dev->strings[i].utf8;
        int n = (int)strlen(u);
        if (2 + 2 * n > (int)USBRAW_PKT_MAX) return false;   // 超 ep0 单包: 拒绝而非截断正文
        uint8_t buf[USBRAW_PKT_MAX];
        buf[0] = (uint8_t)(2 + 2 * n);
        buf[1] = USB_DT_STRING;
        for (int k = 0; k < n; ++k) { buf[2 + 2 * k] = (uint8_t)u[k]; buf[3 + 2 * k] = 0; }
        return ep0_send_data(s.fd, buf, 2 + 2 * n, wLength);
    }
    return false;
}

// GET_DESCRIPTOR 描述符字节源: 设备 / 限定符 / 配置 (含 other-speed 的类型字节
//   翻转, USB 2.0 §9.6.4) / 报告描述符 (类描述符经标准 GET_DESCRIPTOR 取,
//   HID 1.11 §7.1)。返回 true 时长度经出参给出; 返回 false = 本表没有这个描述符
//   (不认识的类型, 或设备未定义它), 调用方照"本表不接"STALL。这个判断留在本地:
//   应答路径的长度字段是 __u32, 拿 −1 当"不认识"送进去会变成 0xFFFFFFFF, 等于把
//   拒绝的理由寄在"内核会驳回一个非法长度"上。未定义的描述符回 STALL 是规范
//   允许的答复 (与下面仅全速设备对限定符的处理同一口径)。
static bool desc_bytes(const UsbRawDeviceDef& d, const usb_ctrlrequest& c,
                       uint8_t* out, int* len) {
    switch (c.wValue >> 8) {
    case USB_DT_DEVICE:
        memcpy(out, &d.device, USB_DT_DEVICE_SIZE);
        *len = USB_DT_DEVICE_SIZE;
        return true;
    case USB_DT_DEVICE_QUALIFIER:
        if (!d.qualifier) return false;               // 仅全速设备: 无限定符, 规范答复是 STALL
        memcpy(out, d.qualifier, sizeof(usb_qualifier_descriptor));
        *len = (int)sizeof(usb_qualifier_descriptor);
        return true;
    case USB_DT_CONFIG:
    case USB_DT_OTHER_SPEED_CONFIG:
        memcpy(out, d.config, d.config_len);
        if ((c.wValue >> 8) == USB_DT_OTHER_SPEED_CONFIG)
            out[1] = USB_DT_OTHER_SPEED_CONFIG;           // 同一配置节, 仅类型字节按规范翻转
        *len = d.config_len;
        return true;
    case HID_DT_REPORT:
        if (!d.report_desc) return false;             // 非 HID 设备无报告描述符
        memcpy(out, d.report_desc, d.report_desc_len);
        *len = d.report_desc_len;
        return true;
    default:
        return false;
    }
}

// ---- ep0 标准请求表 --------------------------------------------------------
// 返回 false = 表未接 (交设备特有请求钩子 / STALL)。SET_CONFIGURATION 在控制
//   循环特判 (状态阶段之后才 CONFIGURE, 见 set_configuration)。
static bool standard_request(UsbRawSession& s, const usb_ctrlrequest& c) {
    uint8_t buf[USBRAW_DESC_MAX];
    int len = 0;
    switch (c.bRequest) {
    case USB_REQ_GET_DESCRIPTOR:
        if ((c.wValue >> 8) == USB_DT_STRING)
            return ep0_send_string(s, c.wValue & 0xff, c.wLength);
        if (!desc_bytes(*s.dev, c, buf, &len))
            return false;                             // 表里没有这个描述符 → 本表不接 (STALL)
        break;
    case USB_REQ_GET_STATUS:
        buf[0] = 0; buf[1] = 0;                           // 设备=总线供电无远程唤醒 / 接口=0 / 端点=无 HALT
        len = 2;
        break;
    case USB_REQ_GET_CONFIGURATION:
        { std::lock_guard<std::mutex> lk(s.mtx); buf[0] = s.cfg_value; }
        len = 1;
        break;
    case USB_REQ_GET_INTERFACE:
        buf[0] = 0;                                       // bAlternateSetting = 0 (唯一接口设置)
        len = 1;
        break;
    case USB_REQ_SET_ADDRESS:                             // 控制器自己应答 (本平台是 tegra-xudc); 若仍收到也零长度收尾
        len = 0;
        break;
    case USB_REQ_SET_INTERFACE:                           // 唯一接口设置, 零长度收尾
        len = 0;
        break;
    case USB_REQ_CLEAR_FEATURE:
    case USB_REQ_SET_FEATURE:
        if ((c.wValue & 0xff) == USB_ENDPOINT_HALT
            && (c.wIndex & 0xff) == s.dev->ep_in.bEndpointAddress) {
            int h;
            { std::lock_guard<std::mutex> lk(s.mtx); h = s.ep_enabled ? s.ep_handle : -1; }
            if (h >= 0)
                ioctl(s.fd, c.bRequest == USB_REQ_CLEAR_FEATURE
                              ? USB_RAW_IOCTL_EP_CLEAR_HALT : USB_RAW_IOCTL_EP_SET_HALT, h);
        }
        len = 0;
        break;
    default:
        return false;
    }
    return ep0_reply(s.fd, c, buf, len);
}

// HID 类请求表 (bmRequestType=0x21/0xA1, 由 boot 接口声明引发): SET_IDLE 被
//   STALL 会令 Windows 的 HID 类驱动初始化失败 (5s 后 RESET 重枚举, 循环至
//   主机放弃轮询) — SET_IDLE/SET_REPORT 因此以零长度成功收尾。
static bool hid_class_request(UsbRawSession& s, const usb_ctrlrequest& c) {
    uint8_t buf[2];
    int len;
    switch (c.bRequest) {
    case 0x01: buf[0] = 0; len = 1; break;               // GET_IDLE: idle rate 0
    case 0x03: buf[0] = 1; len = 1; break;               // GET_PROTOCOL: report 协议
    case 0x09: case 0x0A: case 0x0B:                     // SET_REPORT / SET_IDLE / SET_PROTOCOL
        len = 0;                                         //   参数与数据不消费, 正常收尾
        break;
    default:
        return false;
    }
    return ep0_reply(s.fd, c, buf, len);
}

// ---- OUT 端点: 收尾与使能 (控制线程调用) -----------------------------------
// 使能/失效的次序约束来自内核 raw_gadget: EP_ENABLE 要求端点处于 DISABLED 且
//   该序号无在途请求 (urb_queued → EINVAL/EBUSY), 而在途请求只有把它读回来的
//   那个线程能观察到它结束 — 因此收尾做成"唤醒读线程 → 等它退出读 → DISABLE"。
// 收尾握手 (out_ep_retire): 纪元先失效 (读循环不再续读, 也不重入读), 句柄先撤
//   (刚被唤醒的读线程不会再拿旧句柄开读), 再唤醒/等待在途读, 最后 DISABLE。
static void out_ep_retire(UsbRawSession& s) {
    std::unique_lock<std::mutex> lk(s.mtx);
    const int h = s.out_handle;
    const bool in_read = s.out_reading;
    s.out_handle = -1;
    s.out_enabled = false;
    ++s.out_gen;                                      // 纪元失效: 读循环退出并等待下一纪元
    lk.unlock();

    if (in_read) {
        wake_blocked_io(s.out_th);                    // 在途读: 唤醒至 ioctl 返回
        lk.lock();
        if (!s.out_cv.wait_for(lk, std::chrono::milliseconds(OUT_RETIRE_WAIT_MS),
                               [&] { return !s.out_reading; })) {
            lk.unlock();                              // 唤醒落在"读尚未入队"的窗口内: 交由
            std::cerr << "⚠ OUT 端点: 在途读未在 " << OUT_RETIRE_WAIT_MS  //   下一次使能重试继续收尾
                      << "ms 内收尾\n";
            return;
        }
        lk.unlock();
    }
    if (h >= 0) ioctl(s.fd, USB_RAW_IOCTL_EP_DISABLE, h);
    lk.lock();
    s.out_cv.notify_all();
}

// 使能 (set_configuration 调用): 上一纪元的收尾是异步的, 失败即再收尾一次重试。
static int out_ep_enable(UsbRawSession& s) {
    for (int attempt = 0; attempt < OUT_ENABLE_TRIES; ++attempt) {
        int h = ioctl(s.fd, USB_RAW_IOCTL_EP_ENABLE, &s.dev->ep_out);
        if (h >= 0) return h;
        out_ep_retire(s);
    }
    return -1;
}

// SET_CONFIGURATION: 值 = bConfigurationValue (=1) 时: 使能中断端点 (未使能时;
//   OUT 端点先收尾上一纪元) → 状态阶段 (阻塞至完成) → CONFIGURE (gadget 进入
//   configured 态) → 置 configured 唤醒发送线程 — 状态阶段完成后才宣告配置的
//   次序。值 = 0: 去配置 (两端点收尾)。其余值: 设备只定义唯一配置, STALL。
static void set_configuration(UsbRawSession& s, const usb_ctrlrequest& c) {
    const uint8_t val = c.wValue & 0xff;
    const uint8_t cfg_val = s.dev->config[5];             // 配置节 bConfigurationValue
    if (val != 0 && val != cfg_val) { usbraw_ep0_stall(s); return; }
    if (val == 0) {
        if (s.dev->has_ep_out) out_ep_retire(s);
        { std::lock_guard<std::mutex> lk(s.mtx); s.cfg_value = 0; s.configured = false; }
        ep0_reply(s.fd, c, nullptr, 0);
        return;
    }
    int enabled = 0;
    {
        std::lock_guard<std::mutex> lk(s.mtx);
        if (!s.ep_enabled) {
            enabled = ioctl(s.fd, USB_RAW_IOCTL_EP_ENABLE, &s.dev->ep_in);
            if (enabled >= 0) { s.ep_handle = enabled; s.ep_enabled = true; }
        } else enabled = s.ep_handle;
    }
    if (enabled < 0) {
        if (s.stopping) return;                           // 停机唤醒 (EINTR) 不是端点故障
        usbraw_ep0_stall(s);                              // 配置无法成立: 正式拒绝该请求
        std::cerr << "❌ 中断 IN 端点使能失败: " << strerror(errno) << "\n";
        global_running = false;
        return;
    }
    if (s.dev->has_ep_out) {
        const int oh = out_ep_enable(s);
        if (oh < 0) {
            if (s.stopping) return;
            usbraw_ep0_stall(s);
            std::cerr << "❌ 中断 OUT 端点使能失败: " << strerror(errno) << "\n";
            global_running = false;
            return;
        }
        { std::lock_guard<std::mutex> lk(s.mtx);
          s.out_handle = oh; s.out_enabled = true; ++s.out_gen; }
        s.out_cv.notify_all();
    }
    ep0_reply(s.fd, c, nullptr, 0);                       // 状态阶段 (阻塞至完成)
    if (ioctl(s.fd, USB_RAW_IOCTL_CONFIGURE, 0) < 0) {
        std::cerr << "⚠ CONFIGURE 失败: " << strerror(errno) << "\n";
        return;
    }
    { std::lock_guard<std::mutex> lk(s.mtx); s.cfg_value = val; s.configured = true; }
    s.cv.notify_all();
}

// RESET: 中断端点随重枚举失效 → 使能的一端 DISABLE (若使能), OUT 端点走收尾
//   握手 (在途读必须先返回, 见 out_ep_retire)。SET_CONFIGURATION 到来时再
//   ENABLE (见 set_configuration) — 端点生命周期与官方 raw-gadget 示例一致:
//   在未配置状态 enable 的端点, tegra-xudc 不会为其服务 IN token (主机 IN 轮询
//   永不完成, 数据请求排队无消费)。
static void on_reset(UsbRawSession& s) {
    {
        std::lock_guard<std::mutex> lk(s.mtx);
        if (s.ep_enabled && ioctl(s.fd, USB_RAW_IOCTL_EP_DISABLE, s.ep_handle) == 0)
            s.ep_enabled = false;
        s.cfg_value = 0;
        s.configured = false;
    }
    if (s.dev->has_ep_out) out_ep_retire(s);
}

// ---- 线程 ------------------------------------------------------------------
// 控制线程: EVENT_FETCH 阻塞取事件 → 分派; 唯一从 /dev/raw-gadget 取事件的线程。
static void ctrl_loop(UsbRawSession* s) {
    RawEventBuf b;
    while (true) {
        b.ev()->type = 0;
        b.ev()->length = sizeof(usb_ctrlrequest);     // 缓冲容量; 内核按 min(容量, 事件长) 回拷
        int rv = ioctl(s->fd, USB_RAW_IOCTL_EVENT_FETCH, b.ev());
        if (s->stopping) return;                      // stop() 已置位: 不再触碰会话 fd
        if (rv < 0) {
            if (errno == EINTR) continue;             // 信号打断: 无事件, 重取
            std::cerr << "❌ raw_gadget 事件线程退出: " << strerror(errno) << "\n";
            global_running = false;
            return;
        }
        switch (b.ev()->type) {
        case USB_RAW_EVENT_RESET:                            // 重枚举: 端点失效, 待 SET_CONFIGURATION 重建
            on_reset(*s);
            break;
        case USB_RAW_EVENT_CONTROL: {
            const usb_ctrlrequest& c = *reinterpret_cast<const usb_ctrlrequest*>(b.ev()->data);
            const uint8_t type = c.bRequestType & USB_TYPE_MASK;
            bool answered = false;
            if (type == USB_TYPE_STANDARD) {
                if (c.bRequest == USB_REQ_SET_CONFIGURATION) {
                    set_configuration(*s, c);         // 特判: 状态阶段后才 CONFIGURE
                    answered = true;
                } else answered = standard_request(*s, c);
            } else if (type == USB_TYPE_CLASS) {
                // 类请求路由 (约定见 usbraw.h): 定义了钩子的设备整个类段归钩子,
                //   未定义钩子才走内建 HID 类请求表。
                answered = s->dev->vendor_request ? s->dev->vendor_request(*s, c)
                                                  : hid_class_request(*s, c);
            } else if (s->dev->vendor_request) {      // vendor 段: 仅设了钩子才问
                answered = s->dev->vendor_request(*s, c);
            }
            // 未应答一律 STALL — 拒绝即拒得正式, **不可静默吞掉**: 内核 raw_gadget
            //   在 ep0 仍有在途阶段时对下一个 SETUP 报 -EBUSY, 吞掉一次就让该会话
            //   后续全部控制传输 (含重枚举) 失败。
            if (!answered) usbraw_ep0_stall(*s);
            break;
        }
        case USB_RAW_EVENT_DISCONNECT:
        case USB_RAW_EVENT_SUSPEND:
            { std::lock_guard<std::mutex> lk(s->mtx); s->configured = false; }
            break;
        case USB_RAW_EVENT_RESUME:                        // 挂起期端点与配置有效, 恢复即恢复发送
            { std::lock_guard<std::mutex> lk(s->mtx);
              if (s->cfg_value == s->dev->config[5]) s->configured = true; }
            s->cv.notify_all();
            break;
        default:
            break;
        }
    }
}

// 发送线程: 等 configured+新数据 → 取最新报告槽 → EP_WRITE (阻塞至主机取走) →
//   成功后立刻取最新再发。EP_WRITE 长度 = 提交长度: 短包即包边界 (提交长度由
//   生产者给定, 不取端点 wMaxPacketSize — 报告短于单包时按 wMaxPacketSize 发
//   会把报告补齐成整包)。一次提交 = 一次 EP_WRITE = 一次主机 IN 传输, 因此
//   报告率 = min(拍率, 主机服务率), 与提交率之间没有倍频通路。
//   失败 (链路断/重枚举) → 清 configured 回等待; 重配置后仍连续失败满 10 次
//   = 链路不可用, 停机 (与 evdev 读取侧同一持续硬错判据)。
static void send_loop(UsbRawSession* s) {
    RawIoBuf b;
    b.io()->flags = 0;
    int errs = 0;
    auto win_start = std::chrono::steady_clock::now();
    auto last_done = win_start;
    uint64_t sub0 = 0;                                // 窗口起点的提交计数 (提交由生产线程记)
    int n_done = 0;
    double sum_gap = 0;
    while (true) {
        {
            std::unique_lock<std::mutex> lk(s->mtx);
            s->cv.wait(lk, [&] { return s->stopping.load() || (s->configured && s->slot_fresh); });
            if (s->stopping) return;
            b.io()->ep = s->ep_handle;
            b.io()->length = s->slot_len;
            memcpy(b.payload(), s->slot, s->slot_len);
            s->slot_fresh = false;
        }
        auto now = std::chrono::steady_clock::now();
        if (ioctl(s->fd, USB_RAW_IOCTL_EP_WRITE, b.io()) >= 0) {
            errs = 0;
            if (s->dev->rate_trace) {
                // 完成即主机取走: 相邻完成的间隔均值 = 主机服务周期。窗内出现空档
                //   (>RATE_GAP_MS) 说明流中断 (断链/挂起/主机暂停轮询), 该段不是
                //   稳态服务周期 → 整窗重开, 避免把暂停算成"慢轮询"。
                const double gap = elapsed_ms(now, last_done);
                last_done = now;
                if (gap > RATE_GAP_MS) {
                    win_start = now; sub0 = s->submits; n_done = 0; sum_gap = 0;
                } else {
                    sum_gap += gap;
                    ++n_done;
                }
                const double span = elapsed_ms(now, win_start);
                if (span >= RATE_PRINT_MS) {
                    const uint64_t sub = s->submits;
                    // 提交率与写完成率分开报: 前者是设备侧生产节拍, 后者是主机取走
                    //   报告的节拍。两者相等 = 无积压; 完成率显著更低 = 主机轮询
                    //   上限 (端点 bInterval × 枚举速度) 或宿主调度成了瓶颈。
                    //   OUT 计数是主机侧命令 (LED/力反馈) 的存在性观测: 它在动说明
                    //   收取线程确有必要, 恒零说明该宿主从不写这条管道。
                    std::printf("[%s] 报告率: 提交 %.0fHz (%llu) / 写完成 %.0fHz (mean %.2fms, %d) / OUT %llu\n",
                                s->dev->rate_tag ? s->dev->rate_tag : "USB",
                                sub > sub0 ? (double)(sub - sub0) * 1000.0 / span : 0.0,
                                (unsigned long long)(sub - sub0),
                                n_done ? n_done * 1000.0 / span : 0.0,
                                n_done ? sum_gap / n_done : 0.0, n_done,
                                (unsigned long long)s->outs.load(std::memory_order_relaxed));
                    std::fflush(stdout);
                    win_start = now; sub0 = sub; n_done = 0; sum_gap = 0;
                }
            }
            continue;
        }
        const int e = errno;
        if (s->stopping) return;
        if (e == EINTR) continue;                         // 仅停机/重枚举唤醒路径会到这
        { std::lock_guard<std::mutex> lk(s->mtx); s->configured = false; }
        if (++errs > 10) {
            std::cerr << "❌ 中断 IN 发送持续失败 (" << strerror(e) << "), 停机\n";
            global_running = false;
            return;
        }
    }
}

// OUT 收取线程: 等"有端点的配置纪元" → EP_READ (阻塞) → 收到即丢 (主机侧 LED/
//   力反馈命令无消费方, 收下是端点存在的意义: 只使能不收, 主机的 OUT 传输
//   永远 NAK)。读失败或纪元失效即退出读循环, 端点使能/失效由控制线程收尾。
static void out_loop(UsbRawSession* s) {
    RawIoBuf b;
    uint64_t handled = 0;
    while (true) {
        int h;
        {
            std::unique_lock<std::mutex> lk(s->mtx);
            s->out_cv.wait(lk, [&] { return s->stopping.load() || s->out_gen != handled; });
            if (s->stopping) return;
            handled = s->out_gen;
            h = s->out_handle;
            if (h >= 0) s->out_reading = true;
        }
        while (h >= 0) {
            {
                std::lock_guard<std::mutex> lk(s->mtx);
                if (s->stopping || s->out_gen != handled) break;   // 纪元失效: 不再续读
                b.io()->ep = h;
                b.io()->flags = 0;
                b.io()->length = s->dev->ep_out.wMaxPacketSize;
            }
            if (ioctl(s->fd, USB_RAW_IOCTL_EP_READ, b.io()) < 0) break;   // 重枚举/停机/总线错误
            s->outs.fetch_add(1, std::memory_order_relaxed);
        }
        {
            std::lock_guard<std::mutex> lk(s->mtx);
            s->out_reading = false;
        }
        s->out_cv.notify_all();
    }
}

// ---- UDC 被占 (EBUSY) 的点名与自愈 ------------------------------------------
// UDC 的两个 sysfs 名字 (现场从实例的链接推导, 不写死): unbind/bind 写的是 UDC 的
//   平台设备名 (device 链接基名), 路径里是它的平台驱动名 (device/driver 链接基名;
//   本平台是 tegra-xudc, dwc3 平台同样成立)。
static bool udc_sysfs_names(std::string& pdev, std::string& drv) {
    DIR* d = opendir("/sys/class/udc");
    if (!d) return false;
    struct dirent* de;
    while ((de = readdir(d)) && de->d_name[0] == '.')
        ;
    std::string inst = de ? de->d_name : "";
    closedir(d);
    if (inst.empty()) return false;
    char resolved[PATH_MAX];
    if (!realpath(("/sys/class/udc/" + inst).c_str(), resolved)) return false;
    std::string p = resolved;                         // .../<pdev>/udc/<inst>
    size_t slash = p.rfind('/');  if (slash == std::string::npos) return false;
    p.resize(slash);                                  // .../<pdev>/udc
    slash = p.rfind('/');         if (slash == std::string::npos) return false;
    p.resize(slash);                                  // .../<pdev>
    slash = p.rfind('/');         if (slash == std::string::npos) return false;
    pdev = p.substr(slash + 1);
    char link[PATH_MAX];
    const ssize_t n = readlink((p + "/driver").c_str(), link, sizeof(link) - 1);
    if (n <= 0) return false;
    link[n] = '\0';
    const char* b = strrchr(link, '/');
    drv = b ? b + 1 : link;
    return !pdev.empty() && !drv.empty();
}

// EBUSY 的点名: 占着 UDC 的可以是三种东西 —— 内核 configfs 里遗留的 gadget 实例
//   (setup_mouse.sh 写空它的 UDC 文件即解绑); 一个持有 /dev/raw-gadget 的进程
//   (会话 open 即绑, 只有该进程退出才释放; configfs 那边怎么腾都无效); 以及一个
//   **已死会话的内核残绑定** —— 进程在端点传输中途被杀时, 那条卡死的 dequeue 会把
//   UDC 留在一个没有进程的会话上, 扫 /proc 扫不到任何人, configfs 也是空的, 唯一
//   的恢复是把 UDC 的平台驱动解绑再绑回 (口径与出处见 AGENTS.md 的板端事实一节)。
//   前两种在这里点得出来 (列出 pid / 指向脚本), 第三种以"排除法"呈现: 两种都查无
//   时给出解绑/绑回命令, 人不用再翻文档。自身持着一份描述符 (会话已 open) 是既定
//   事实, 排除自己。
static void report_udc_holders() {
    std::string pdev, drv;
    const bool named = udc_sysfs_names(pdev, drv);
    const std::vector<std::pair<int, std::string>> holders =
        proc_fd_holders("/dev/raw-gadget", (int)getpid());
    if (holders.empty()) {
        std::cerr << "   未见持有 /dev/raw-gadget 的进程。两种可能:\n"
                     "   · 内核 configfs 里遗留的 gadget 实例 → sudo bash scripts/setup_mouse.sh 解绑\n";
        if (named)
            std::cerr << "   · configfs 已空而仍 EBUSY: 上一个会话被杀时端点传输卡死在内核, UDC 挂在一个\n"
                         "     已无进程的会话上 —— 解绑再绑回 " << drv << " 重建 (数秒, 不掉其它功能):\n"
                         "     echo " << pdev << " | sudo tee /sys/bus/platform/drivers/" << drv << "/unbind\n"
                         "     echo " << pdev << " | sudo tee /sys/bus/platform/drivers/" << drv << "/bind\n";
        else
            std::cerr << "   · configfs 已空而仍 EBUSY: 上一个会话被杀时端点传输卡死在内核, UDC 挂在一个\n"
                         "     已无进程的会话上 —— 解绑再绑回 UDC 的平台驱动是唯一的恢复\n";
        return;
    }
    std::cerr << "   UDC 归这些进程 (各自持有 /dev/raw-gadget, 直到它退出):\n";
    for (const auto& h : holders)
        std::cerr << "     pid " << h.first << ": "
                  << (h.second.empty() ? "(命令行读不到)" : h.second) << "\n";
    std::cerr << "   先停掉上面列出的进程 (kill <pid>) 再启动 —— configfs 解绑对它们无效\n";
}

// 第三种占用 (已死会话的内核残绑定) 的自愈: 判据是"没有任何进程持有 /dev/raw-gadget" ——
//   活着的持有者一定有那个 fd, 扫得到; 反过来扫不到就只剩残绑定 (configfs 那一路归
//   setup_mouse.sh, 它在每次启动前都会清)。做法就是上一条报文里的解绑/绑回 (dwc3 平台
//   实测有效, 数秒、不掉其它功能; 强制解绑会让卡住的 ioctl 返回, 内核会因此留一条一次性
//   oops 记录, 响但无碍)。root 部署形态 (systemd 服务) 直接写 sysfs; 非 root 时两个
//   open 都失败, 按自愈不成立出去, 手工那条路照旧。
static bool udc_strand_recover() {
    if (!proc_fd_holders("/dev/raw-gadget", (int)getpid()).empty()) return false;
    std::string pdev, drv;
    if (!udc_sysfs_names(pdev, drv)) return false;
    const std::string base = "/sys/bus/platform/drivers/" + drv + "/";
    auto put = [&](const char* leaf) {
        const int fd = open((base + leaf).c_str(), O_WRONLY);
        if (fd < 0) return false;
        const bool ok = write(fd, pdev.c_str(), pdev.size()) == (ssize_t)pdev.size();
        close(fd);
        return ok;
    };
    if (!put("unbind")) return false;
    usleep(200 * 1000);
    if (!put("bind")) return false;
    usleep(500 * 1000);                       // 等 UDC 重新注册 (实测数秒内可再用)
    return true;
}

// ---- 生命周期 --------------------------------------------------------------
bool usbraw_start(UsbRawSession& s, const UsbRawDeviceDef& dev) {
    if (dev.config_len > USBRAW_DESC_MAX || dev.report_desc_len > USBRAW_DESC_MAX) {
        std::cerr << "❌ 设备定义描述符超应答缓冲上限 (" << USBRAW_DESC_MAX << "B)\n";
        return false;
    }
    if (dev.ep_in.wMaxPacketSize == 0 || dev.ep_in.wMaxPacketSize > USBRAW_PKT_MAX
        || (dev.has_ep_out && (dev.ep_out.wMaxPacketSize == 0
                               || dev.ep_out.wMaxPacketSize > USBRAW_PKT_MAX))) {
        std::cerr << "❌ 设备定义端点包长非法 (须 1.." << USBRAW_PKT_MAX << ")\n";
        return false;
    }
    install_wake_handler();
    s.dev = &dev;
    struct usb_raw_init init{};
    if (!discover_udc(&init)) {
        std::cerr << "❌ UDC 名字发现失败 (/sys/class/udc 无实例)\n";
        return false;
    }
    init.speed = (uint8_t)dev.speed;      // 端点 bInterval 的时间单位随之确定 (见 UsbRawDeviceDef)
    s.fd = open("/dev/raw-gadget", O_RDWR);
    if (s.fd < 0) {
        std::cerr << "❌ 无法打开 /dev/raw-gadget (" << strerror(errno) << ")\n"
                  << "   模块缺失/未载 → 本机内核须先具备 raw_gadget (modprobe;"
                  << " 缺失时按内核文档自行构建)\n"
                  << "   权限不足       → sudo bash scripts/setup_mouse.sh\n";
        return false;
    }
    if (ioctl(s.fd, USB_RAW_IOCTL_INIT, &init) < 0) {
        const int e = errno;
        std::cerr << "❌ raw_gadget INIT 失败: " << strerror(e) << "\n";
        if (e == EBUSY) report_udc_holders();
        close(s.fd); s.fd = -1;
        return false;
    }
    if (ioctl(s.fd, USB_RAW_IOCTL_RUN, 0) < 0) {
        int e = errno;
        std::cerr << "❌ raw_gadget RUN 失败: " << strerror(e) << "\n";
        if (e == EBUSY) {
            report_udc_holders();
            // 点完名再动手: 判据 (无持有者) 成立就把 UDC 的残绑定清掉, 然后**重试一次 RUN** ——
            //   会话 INIT 过但没 RUN 过, 控制器重建后同一个 fd 可以再试 (试不成仍按失败出去,
            //   不把状态弄得更糟: 手工那条路照旧)。
            if (udc_strand_recover()) {
                std::cerr << "   → 已解绑/绑回 UDC 的平台驱动 (清死会话残绑定), 重试 RUN\n";
                if (ioctl(s.fd, USB_RAW_IOCTL_RUN, 0) == 0) e = 0;
                else std::cerr << "   ⚠ 重试仍失败: " << strerror(errno) << "\n";
            }
        }
        if (e != 0) { close(s.fd); s.fd = -1; return false; }
    }
    // 请求电流 = 配置节 bMaxPower 声明值 (uapi 单位 2mA, 与 bMaxPower 同单位;
    //   内核侧 usb_gadget_vbus_draw(2 × value) mA。传 mA 会请求 2 倍), 须在
    //   RUN 之后 (驱动要求 RUNNING 态)
    const uint32_t vbus_2ma = (uint32_t)dev.config[8];
    if (ioctl(s.fd, USB_RAW_IOCTL_VBUS_DRAW, vbus_2ma) < 0)
        std::cerr << "⚠ VBUS_DRAW 失败: " << strerror(errno) << "\n";

    s.ctrl_th = std::thread(ctrl_loop, &s);
    s.send_th = std::thread(send_loop, &s);
    if (dev.has_ep_out) s.out_th = std::thread(out_loop, &s);
    std::cout << "✅ raw_gadget 会话: UDC " << init.device_name
              << " (driver " << init.driver_name << ", "
              << (dev.speed == USB_SPEED_FULL ? "full" : dev.speed == USB_SPEED_HIGH ? "high" : "?")
              << "-speed, IN bInterval=" << (int)dev.ep_in.bInterval
              << " → 轮询 " << (dev.speed == USB_SPEED_FULL
                                    ? 1000 / (int)dev.ep_in.bInterval
                                    : 8000 >> ((int)dev.ep_in.bInterval - 1))
              << "Hz 上限, " << (int)vbus_2ma * 2 << "mA)\n";
    return true;
}

void usbraw_stop(UsbRawSession& s) {
    {
        std::lock_guard<std::mutex> lk(s.mtx);
        if (s.stopping.exchange(true)) return;
    }
    s.cv.notify_all();
    s.out_cv.notify_all();
    // 在途 ioctl 持有文件引用, close 无法驱动 release (见 "端点 ioctl 的唤醒信号"):
    //   三个线程各自阻塞在自己的 ioctl 上, 一一叫回来再 close。
    wake_blocked_io(s.ctrl_th);
    wake_blocked_io(s.send_th);
    wake_blocked_io(s.out_th);
    if (s.fd >= 0) close(s.fd);                           // close 即解绑 UDC (见文件头)
    s.fd = -1;
    if (s.ctrl_th.joinable()) s.ctrl_th.join();
    if (s.send_th.joinable()) s.send_th.join();
    if (s.out_th.joinable()) s.out_th.join();
}

void usbraw_submit(UsbRawSession& s, const uint8_t* rpt, uint16_t len) {
    if (!s.dev || len == 0 || len > USBRAW_PKT_MAX
        || len > s.dev->ep_in.wMaxPacketSize) return;     // 超单包的报告不是一次传输
    {
        std::lock_guard<std::mutex> lk(s.mtx);
        memcpy(s.slot, rpt, len);
        s.slot_len = len;
        s.slot_fresh = true;
    }
    s.submits.fetch_add(1, std::memory_order_relaxed);
    s.cv.notify_one();
}

// ---- 设备特有请求钩子的应答手段 --------------------------------------------
bool usbraw_ep0_write(UsbRawSession& s, const void* data, int len, int wLength) {
    if (len > wLength || len > (int)USBRAW_PKT_MAX) return false;
    return ep0_send_data(s.fd, (const uint8_t*)data, len, wLength);
}
bool usbraw_ep0_read(UsbRawSession& s, void* data, int max_len) {
    if (max_len > (int)USBRAW_PKT_MAX) return false;
    RawIoBuf b;
    b.io()->ep = 0;
    b.io()->flags = 0;
    b.io()->length = max_len;
    int rv = ioctl(s.fd, USB_RAW_IOCTL_EP0_READ, b.io());
    if (rv < 0) return false;
    if (rv > 0) memcpy(data, b.payload(), rv);
    return true;
}
void usbraw_ep0_stall(UsbRawSession& s) {
    ioctl(s.fd, USB_RAW_IOCTL_EP0_STALL, 0);
}
