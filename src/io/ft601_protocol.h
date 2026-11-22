// ============================================================================
//  ft601_protocol.h — FT601 自制 HDMI 采集卡的线协议与像素转换 (无设备依赖):
//    FPGA 已把输入居中裁成 640×640 并按行发送: 16B 包头 + 1600B 载荷,
//    fmt=5 是 BT.709 limited 的 packed YUV42210 (每 5 字节 = 2 像素:
//    Cb[9:0] | Y0[19:10] | Y1[29:20] | Cr[39:30], 小端 40-bit 字)。
//    本模块只做字节流解析 (任意分包/垃圾前缀下按同步字重同步)、完整帧判定
//    (640 行齐全、无 OVERRUN) 与 YUV42210→BGR 的定点转换; USB 侧在
//    ft601_capture.cu。
//
//  同步字在包头 [9..11] = C2 51 A5; 状态/心跳包是 16B 无载荷 (typ=1,
//  line_idx=0xFFFF)。`drop_cnt` 是 FPGA 累计丢行数, 帧完整性仍以本层的
//  行位图为准。
// ============================================================================

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

constexpr int FT601_CROP_W = 640;
constexpr int FT601_CROP_H = 640;
constexpr int FT601_LINE_PAYLOAD = FT601_CROP_W * 5 / 2;          // 1600 B (2 像素/5B)
constexpr int FT601_LINE_BYTES = 16 + FT601_LINE_PAYLOAD;         // 1616 B
constexpr int FT601_FRAME_BYTES = FT601_LINE_PAYLOAD * FT601_CROP_H;

// -d 的取值是否为自制采集卡 ("ft601", 大小写不敏感)
bool ft601_is_source(const std::string& spec);

// USB 上是否存在 0403:601f (只读 sysfs, 不打开设备)
bool ft601_present();

// packed YUV42210 (BT.709 limited) → BGR8。width 必须为偶数;
// raw 的长度 = width*height*5/2。定点系数与范围见实现处。
void ft601_yuv42210_to_bgr(const uint8_t* raw, int width, int height, cv::Mat& bgr);

// 行包 → 完整帧。feed() 接受任意字节边界; 每凑齐一帧 (640 行、无缺行、
// 无 OVERRUN) 调用一次 on_frame(data, FT601_FRAME_BYTES), data 只在回调期间有效。
class Ft601LineAssembler {
public:
    using FrameFn = std::function<void(const uint8_t*, size_t)>;

    explicit Ft601LineAssembler(FrameFn on_frame);

    // 清空解析状态与未成帧数据 (计数保留, 便于跨重连累计)
    void reset();

    void feed(const uint8_t* data, size_t len);

    uint64_t frames() const { return frames_; }
    uint64_t dropped() const { return dropped_; }
    uint64_t gaps() const { return gaps_; }
    uint64_t overruns() const { return overruns_; }
    uint64_t resyncs() const { return resyncs_; }

private:
    void start_frame(uint32_t frame_idx);
    void finish_frame();

    FrameFn on_frame_;
    std::vector<uint8_t> pending_;
    std::vector<uint8_t> build_;
    std::vector<uint8_t> seen_;
    uint32_t cur_frame_ = 0xFFFFFFFFu;
    uint16_t expected_line_ = 0;
    bool frame_bad_ = false;
    uint64_t frames_ = 0, dropped_ = 0, gaps_ = 0, overruns_ = 0, resyncs_ = 0;
};
