// ============================================================================
//  capture_source.h — 采集源接口: ai_thread 只依赖 read(cv::Mat&) 这一层,
//    UVC 采集卡 (GStreamer) 与 FT601 自制 HDMI 采集卡是两条互斥的实现。
//    选择在启动参数里 (capture.cu 按 -d 的值构造其中一个), 未选中的那条通路
//    不打开设备、不加载它的库。
// ============================================================================

#pragma once

#include <opencv2/core.hpp>

#include <chrono>
#include <string>

class FrameSource {
public:
    virtual ~FrameSource() = default;

    // 打开源; 失败时 err 说明原因 (调用方打印并退出/重建)
    virtual bool open(std::string& err) = 0;

    // 阻塞取下一帧 (BGR 8-bit); t_delivery = 帧到齐交付时刻 (取帧返回处):
    //   标定以它为锚测纯采集/物理环路延迟 L_cap (命令 → 帧到齐), 常规帧以此作为
    //   CPU 处理段 L_cpu 的起点, 与推理段 L_infer 共同组成总延迟 L_total。
    //   返回 false = 源已停止或不可恢复 (调用方重建)
    virtual bool read(cv::Mat& frame, std::chrono::steady_clock::time_point& t_delivery) = 0;

    // 关闭并释放设备; 幂等
    virtual void close() = 0;

    virtual bool is_open() const = 0;
};
