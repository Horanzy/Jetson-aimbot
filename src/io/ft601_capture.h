// ============================================================================
//  ft601_capture.h — FT601 自制 HDMI 采集卡的取帧源 (FrameSource 实现)。
//    只在 -d ft601 时构造: libftd3xx 由 open() 用 dlopen 按需加载, 普通 UVC
//    通路不会加载它, 也不会有任何 USB/FTDI 初始化。
//
//    USB 侧: 8 个 512KB 异步 IN 传输持续排空 (SDK 的满速形态), 行包交给
//    Ft601LineAssembler, 完整帧连同**整帧到齐时刻** (ready_t) 放进 latest-slot;
//    read() 只取最新完整帧, 返回该交付时刻并转成 BGR —— 推理比采集慢时丢的是
//    旧帧而不是 USB 背压, 转换耗时也不进标定 L。
// ============================================================================

#pragma once

#include <memory>
#include <string>

#include "io/capture_source.h"

class Ft601Capture final : public FrameSource {
public:
    Ft601Capture();
    ~Ft601Capture() override;

    bool open(std::string& err) override;
    bool read(cv::Mat& frame, std::chrono::steady_clock::time_point& t_delivery) override;
    // 直接拷贝最新完整帧的原始 packed YUV42210 载荷 (跳过 CPU 色彩转换, 供 GPU 预处理直读)
    bool read_raw(uint8_t* dst, size_t dst_bytes,
                  std::chrono::steady_clock::time_point& t_delivery);
    void close() override;
    bool is_open() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
