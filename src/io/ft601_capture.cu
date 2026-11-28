// ============================================================================
//  ft601_capture.cu — FT601 自制 HDMI 采集卡的 D3XX 异步取帧源。
//    8 × 512KB 的异步 IN 传输持续排空 (SDK 的满速形态); 行包交给
//    Ft601LineAssembler, 完整帧放进 latest-slot, read() 只取最新一帧并
//    转 BGR — 推理慢于采集时丢旧帧, 不让 USB 队列积压。
//
//    libftd3xx 用 dlopen 按需加载: 选 UVC 时本文件里的 USB 代码一次都不执行,
//    二进制也不带 libftd3xx 的运行时依赖。
// ============================================================================

#include "io/ft601_capture.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <dlfcn.h>
#include <ftd3xx.h>

#include "io/ft601_protocol.h"

namespace {

constexpr int XFER_SIZE = 512 * 1024;
constexpr int NSLOTS = 8;
constexpr UCHAR EP_IN = 0x82;
constexpr UCHAR EP_OUT = 0x02;
constexpr DWORD PIPE_TIMEOUT_MS = 2000;

struct Ft601Api {
    void* lib = nullptr;
    decltype(&FT_Create) create = nullptr;
    decltype(&FT_Close) close = nullptr;
    decltype(&FT_SetPipeTimeout) set_pipe_timeout = nullptr;
    decltype(&FT_WritePipe) write_pipe = nullptr;
    decltype(&FT_InitializeOverlapped) init_overlapped = nullptr;
    decltype(&FT_ReadPipeAsync) read_pipe_async = nullptr;
    decltype(&FT_GetOverlappedResult) get_overlapped_result = nullptr;
    decltype(&FT_ReleaseOverlapped) release_overlapped = nullptr;
    decltype(&FT_AbortPipe) abort_pipe = nullptr;

    bool load(std::string& err) {
        const char* candidates[] = {"libftd3xx.so", "/usr/local/lib/libftd3xx.so"};
        for (const char* name : candidates) {
            lib = dlopen(name, RTLD_NOW | RTLD_LOCAL);
            if (lib) break;
        }
        if (!lib) {
            const char* e = dlerror();
            err = std::string("libftd3xx 未安装或无法加载") +
                  (e ? (std::string(": ") + e) : std::string());
            return false;
        }
        auto sym = [&](const char* name) -> void* { return dlsym(lib, name); };
        create = reinterpret_cast<decltype(create)>(sym("FT_Create"));
        close = reinterpret_cast<decltype(close)>(sym("FT_Close"));
        set_pipe_timeout = reinterpret_cast<decltype(set_pipe_timeout)>(sym("FT_SetPipeTimeout"));
        write_pipe = reinterpret_cast<decltype(write_pipe)>(sym("FT_WritePipe"));
        init_overlapped = reinterpret_cast<decltype(init_overlapped)>(sym("FT_InitializeOverlapped"));
        read_pipe_async = reinterpret_cast<decltype(read_pipe_async)>(sym("FT_ReadPipeAsync"));
        get_overlapped_result = reinterpret_cast<decltype(get_overlapped_result)>(sym("FT_GetOverlappedResult"));
        release_overlapped = reinterpret_cast<decltype(release_overlapped)>(sym("FT_ReleaseOverlapped"));
        abort_pipe = reinterpret_cast<decltype(abort_pipe)>(sym("FT_AbortPipe"));
        if (!create || !close || !set_pipe_timeout || !write_pipe || !init_overlapped ||
            !read_pipe_async || !get_overlapped_result || !release_overlapped || !abort_pipe) {
            unload();
            err = "libftd3xx 缺少必需的导出符号";
            return false;
        }
        return true;
    }

    void unload() {
        create = nullptr; close = nullptr; set_pipe_timeout = nullptr;
        write_pipe = nullptr; init_overlapped = nullptr; read_pipe_async = nullptr;
        get_overlapped_result = nullptr; release_overlapped = nullptr; abort_pipe = nullptr;
        if (lib) { dlclose(lib); lib = nullptr; }
    }
};

} // namespace

struct Ft601Capture::Impl {
    Ft601Api api;
    FT_HANDLE h = nullptr;
    std::atomic<bool> stop{false};
    std::atomic<bool> opened{false};
    std::thread th;

    std::mutex mtx;
    std::condition_variable cv;
    std::vector<uint8_t> ready;
    std::vector<uint8_t> consume;
    std::chrono::steady_clock::time_point ready_t{};
    uint64_t seq = 0, consumed = 0;

    Ft601LineAssembler asm_{[this](const uint8_t* d, size_t n) { publish(d, n); }};
    std::array<std::vector<uint8_t>, NSLOTS> bufs;
    std::array<OVERLAPPED, NSLOTS> ovs{};
    std::array<ULONG, NSLOTS> got{};
    int inited = 0;

    void publish(const uint8_t* d, size_t n) {
        if (n != (size_t)FT601_FRAME_BYTES) return;
        std::lock_guard<std::mutex> lk(mtx);
        ready.assign(d, d + n);
        ready_t = std::chrono::steady_clock::now();   // 整帧到齐的时刻 = 帧交付
        ++seq;
        cv.notify_one();
    }

    void fail(const char* what, FT_STATUS st) {
        std::fprintf(stderr, "⚠ [FT601] %s st=%u\n", what, (unsigned)st);
    }

    void run() {
        int slot = 0;
        auto t_last = std::chrono::steady_clock::now();
        uint64_t f_last = asm_.frames();
        while (!stop.load(std::memory_order_relaxed)) {
            ULONG n = 0;
            FT_STATUS st = api.get_overlapped_result(h, &ovs[(size_t)slot], &n, 1);
            if (stop.load(std::memory_order_relaxed)) break;
            if (st != FT_OK) { fail("FT_GetOverlappedResult", st); break; }
            if (n) asm_.feed(bufs[(size_t)slot].data(), n);
            got[(size_t)slot] = 0;
            st = api.read_pipe_async(h, 0, bufs[(size_t)slot].data(), XFER_SIZE,
                                     &got[(size_t)slot], &ovs[(size_t)slot]);
            if (st != FT_OK && st != FT_IO_PENDING) { fail("FT_ReadPipeAsync", st); break; }
            slot = (slot + 1) % NSLOTS;

            auto now = std::chrono::steady_clock::now();
            const double dt = std::chrono::duration<double>(now - t_last).count();
            if (dt >= 10.0) {
                const uint64_t f = asm_.frames();
                const double df = (double)(f - f_last);
                std::printf("[FT601] %.1f fps, %.1f MB/s  frames=%llu dropped=%llu gaps=%llu "
                            "overruns=%llu resyncs=%llu\n",
                            df / dt, df * FT601_FRAME_BYTES / dt / 1e6,
                            (unsigned long long)f, (unsigned long long)asm_.dropped(),
                            (unsigned long long)asm_.gaps(),
                            (unsigned long long)asm_.overruns(),
                            (unsigned long long)asm_.resyncs());
                std::fflush(stdout);
                t_last = now;
                f_last = f;
            }
        }
        opened.store(false, std::memory_order_release);
        cv.notify_all();
    }

    bool start(std::string& err) {
        if (!api.load(err)) return false;

        FT_HANDLE handle = nullptr;
        FT_STATUS st = api.create(nullptr, FT_OPEN_BY_INDEX, &handle);
        if (st != FT_OK || !handle) {
            err = "FT_Create 失败 (st=" + std::to_string((unsigned)st) +
                  "; 采集卡是否在位/被其它进程占用?)";
            api.unload();
            return false;
        }
        h = handle;
        api.set_pipe_timeout(h, EP_IN, PIPE_TIMEOUT_MS);
        api.set_pipe_timeout(h, EP_OUT, PIPE_TIMEOUT_MS);

        // 退出测试流, 恢复视频 (SDK 的 BFCP 0x11); 控制写失败不阻止取流
        uint8_t bfcp[16] = {'B', 'F', 'C', 'P', 0x11, 0x08};
        ULONG sent = 0;
        api.write_pipe(h, EP_OUT, bfcp, sizeof(bfcp), &sent, 500);

        for (int i = 0; i < NSLOTS; ++i) {
            bufs[(size_t)i].resize(XFER_SIZE);
            got[(size_t)i] = 0;
            std::memset(&ovs[(size_t)i], 0, sizeof(OVERLAPPED));
            st = api.init_overlapped(h, &ovs[(size_t)i]);
            if (st != FT_OK) {
                err = "FT_InitializeOverlapped 失败 (st=" + std::to_string((unsigned)st) + ")";
                return false;
            }
            ++inited;
            st = api.read_pipe_async(h, 0, bufs[(size_t)i].data(), XFER_SIZE,
                                     &got[(size_t)i], &ovs[(size_t)i]);
            if (st != FT_OK && st != FT_IO_PENDING) {
                err = "FT_ReadPipeAsync 失败 (st=" + std::to_string((unsigned)st) + ")";
                return false;
            }
        }

        {
            std::lock_guard<std::mutex> lk(mtx);
            ready.assign(FT601_FRAME_BYTES, 0);
            consume.assign(FT601_FRAME_BYTES, 0);
            ready_t = std::chrono::steady_clock::time_point{};
            seq = consumed = 0;
        }
        asm_.reset();
        stop.store(false, std::memory_order_relaxed);
        opened.store(true, std::memory_order_release);
        th = std::thread([this] { run(); });
        return true;
    }

    void shutdown() {
        stop.store(true, std::memory_order_relaxed);
        cv.notify_all();
        if (h) api.abort_pipe(h, EP_IN);
        if (th.joinable()) th.join();
        if (h) {
            for (int i = 0; i < inited; ++i)
                api.release_overlapped(h, &ovs[(size_t)i]);
            api.close(h);
            h = nullptr;
        }
        inited = 0;
        api.unload();
        opened.store(false, std::memory_order_release);
        std::lock_guard<std::mutex> lk(mtx);
        ready.clear();
        consume.clear();
        seq = consumed = 0;
    }
};

Ft601Capture::Ft601Capture() : impl_(std::make_unique<Impl>()) {}

Ft601Capture::~Ft601Capture() { close(); }

bool Ft601Capture::open(std::string& err) {
    close();
    if (!impl_->start(err)) {
        impl_->shutdown();
        return false;
    }
    return true;
}

bool Ft601Capture::read_raw(uint8_t* dst, size_t dst_bytes,
                            std::chrono::steady_clock::time_point& t_delivery) {
    if (!dst || dst_bytes < (size_t)FT601_FRAME_BYTES) return false;
    std::unique_lock<std::mutex> lk(impl_->mtx);
    impl_->cv.wait(lk, [&] {
        return impl_->seq > impl_->consumed || !impl_->opened.load() ||
               impl_->stop.load();
    });
    if (impl_->seq == impl_->consumed) return false;
    std::memcpy(dst, impl_->ready.data(), FT601_FRAME_BYTES);
    impl_->consumed = impl_->seq;
    t_delivery = impl_->ready_t;
    return true;
}

bool Ft601Capture::read(cv::Mat& frame, std::chrono::steady_clock::time_point& t_delivery) {
    if (!read_raw(impl_->consume.data(), impl_->consume.size(), t_delivery)) return false;
    ft601_yuv42210_to_bgr(impl_->consume.data(), FT601_CROP_W, FT601_CROP_H, frame);
    return true;
}

void Ft601Capture::close() {
    if (impl_) impl_->shutdown();
}

bool Ft601Capture::is_open() const { return impl_ && impl_->opened.load(); }
