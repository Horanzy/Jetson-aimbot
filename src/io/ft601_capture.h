// ============================================================================
//  ft601_capture.h — FT601 自制 HDMI 采集卡的取帧源 (FrameSource 实现)。
//    只在 -d ft601 时构造: libftd3xx 由 open() 用 dlopen 按需加载, 普通 UVC
//    通路不会加载它, 也不会有任何 USB/FTDI 初始化。
//
//    USB 侧: 8 个 512KB 异步 IN 传输持续排空 (SDK 的满速形态), 行包交给
//    Ft601LineAssembler, 完整帧放进 latest-slot; read() 只取最新完整帧并
//    转成 BGR, 因此推理比采集慢时丢的是旧帧而不是 USB 背压。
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
    bool read(cv::Mat& frame) override;
    void close() override;
    bool is_open() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
