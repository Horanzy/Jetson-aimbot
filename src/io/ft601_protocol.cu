// ============================================================================
//  ft601_protocol.cu — 线协议解析、完整帧判定与 packed YUV42210→BGR。
//    协议常量与 RT L 的线格式同源: 16B 头 + 1600B/行, 帧 = 640 行。
//    解析器接受任意分包边界 (USB URB 与行包不对齐), 用包头 [9..11] 的
//    C2 51 A5 重同步; 完整帧必须 640 行齐全、无 OVERRUN、行号无缺。
// ============================================================================

#include "io/ft601_protocol.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>

#include <dirent.h>

namespace {

constexpr uint8_t SYNC0 = 0xC2, SYNC1 = 0x51, SYNC2 = 0xA5;
constexpr uint8_t FLAG_EOLF = 0x01, FLAG_OVERRUN = 0x02;
constexpr uint8_t TYPE_LINE = 0, TYPE_STATUS = 1;
constexpr uint8_t FMT_PACKED42210 = 5;

uint32_t u32le(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

struct YuvLut {
    int16_t y[1024];
    int16_t cb[1024];
    int16_t cr[1024];
    YuvLut() {
        for (int i = 0; i < 1024; ++i) {
            int yv = (int)std::lround((i - 64) * 255.0 / 876.0);   // BT.709 limited: Y 64..940
            y[i] = (int16_t)std::clamp(yv, 0, 255);
            cb[i] = (int16_t)std::lround((i - 512) * 255.0 / 896.0);  // Cb/Cr 64..960
            cr[i] = cb[i];
        }
    }
};

const YuvLut& yuv_lut() {
    static const YuvLut lut;
    return lut;
}

inline uint8_t clamp8(int v) {
    return (uint8_t)std::clamp(v, 0, 255);
}

} // namespace

bool ft601_is_source(const std::string& spec) {
    std::string s;
    s.reserve(spec.size());
    for (char c : spec) s.push_back((char)std::tolower((unsigned char)c));
    return s == "ft601";
}

bool ft601_present() {
    DIR* d = opendir("/sys/bus/usb/devices");
    if (!d) return false;
    bool found = false;
    while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        const std::string base = std::string("/sys/bus/usb/devices/") + e->d_name;
        std::ifstream vid(base + "/idVendor"), pid(base + "/idProduct");
        std::string sv, sp;
        if (vid >> sv && pid >> sp && sv == "0403" && sp == "601f") {
            found = true;
            break;
        }
    }
    closedir(d);
    return found;
}

void ft601_yuv42210_to_bgr(const uint8_t* raw, int width, int height, cv::Mat& bgr) {
    if (!raw || width <= 0 || height <= 0 || (width & 1)) {
        bgr.release();
        return;
    }
    bgr.create(height, width, CV_8UC3);
    const YuvLut& L = yuv_lut();
    const uint8_t* p = raw;
    for (int y = 0; y < height; ++y) {
        uint8_t* out = bgr.ptr<uint8_t>(y);
        for (int x = 0; x < width; x += 2) {
            const uint64_t v = (uint64_t)p[0] | ((uint64_t)p[1] << 8) |
                               ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24) |
                               ((uint64_t)p[4] << 32);
            const int cb = L.cb[v & 0x3FF];
            const int y0 = L.y[(v >> 10) & 0x3FF];
            const int y1 = L.y[(v >> 20) & 0x3FF];
            const int cr = L.cr[(v >> 30) & 0x3FF];
            // BT.709: R = Y + 1.5748 Cr, G = Y − 0.1873 Cb − 0.4681 Cr,
            //          B = Y + 1.8556 Cb。8.8 定点 (×256) 后算术右移; 系数与
            //          SDK 的 save_ppm 同一组 (403/48/120/475)。
            const int r0 = y0 + ((cr * 403) >> 8);
            const int g0 = y0 - ((cb * 48) >> 8) - ((cr * 120) >> 8);
            const int b0 = y0 + ((cb * 475) >> 8);
            const int r1 = y1 + ((cr * 403) >> 8);
            const int g1 = y1 - ((cb * 48) >> 8) - ((cr * 120) >> 8);
            const int b1 = y1 + ((cb * 475) >> 8);
            out[0] = clamp8(b0); out[1] = clamp8(g0); out[2] = clamp8(r0);
            out[3] = clamp8(b1); out[4] = clamp8(g1); out[5] = clamp8(r1);
            out += 6;
            p += 5;
        }
    }
}

Ft601LineAssembler::Ft601LineAssembler(FrameFn on_frame)
    : on_frame_(std::move(on_frame)),
      build_(FT601_FRAME_BYTES),
      seen_(FT601_CROP_H, 0) {
    pending_.reserve(2 * FT601_LINE_BYTES);
}

void Ft601LineAssembler::reset() {
    pending_.clear();
    std::fill(build_.begin(), build_.end(), 0);
    std::fill(seen_.begin(), seen_.end(), 0);
    cur_frame_ = 0xFFFFFFFFu;
    expected_line_ = 0;
    frame_bad_ = false;
}

void Ft601LineAssembler::start_frame(uint32_t frame_idx) {
    if (cur_frame_ != 0xFFFFFFFFu) ++dropped_;
    cur_frame_ = frame_idx;
    expected_line_ = 0;
    frame_bad_ = false;
    std::fill(seen_.begin(), seen_.end(), 0);
}

void Ft601LineAssembler::finish_frame() {
    if (cur_frame_ != 0xFFFFFFFFu) {
        if (!frame_bad_ && expected_line_ == FT601_CROP_H) {
            ++frames_;
            if (on_frame_) on_frame_(build_.data(), build_.size());
        } else {
            ++dropped_;
        }
    }
    cur_frame_ = 0xFFFFFFFFu;
    expected_line_ = 0;
    frame_bad_ = false;
}

void Ft601LineAssembler::feed(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;
    pending_.insert(pending_.end(), data, data + len);

    size_t off = 0;
    while (pending_.size() - off >= 16) {
        const uint8_t* p = pending_.data() + off;
        if (p[9] != SYNC0 || p[10] != SYNC1 || p[11] != SYNC2) {
            ++off;
            ++resyncs_;
            continue;
        }
        const uint32_t frame_idx = u32le(p);
        const uint32_t w1 = u32le(p + 4);
        const uint8_t b8 = p[8];
        const uint8_t flags = b8 & 0x03;
        const uint8_t typ = (b8 >> 5) & 0x07;
        const uint8_t fmt = (b8 >> 2) & 0x07;

        if (typ == TYPE_STATUS) {
            // 无载荷心跳: line_idx = 0xFFFF, EOLF 置位; 其余位是心跳页/状态字
            if ((w1 & 0xFFFFu) != 0xFFFFu || !(flags & FLAG_EOLF)) {
                ++off;
                ++resyncs_;
                continue;
            }
            off += 16;
            continue;
        }
        if (typ != TYPE_LINE) {
            ++off;
            ++resyncs_;
            continue;
        }

        const uint16_t line = (uint16_t)(w1 & 0x3FF);
        const bool eolf = (flags & FLAG_EOLF) != 0;
        if (fmt != FMT_PACKED42210 || line >= FT601_CROP_H ||
            eolf != (line == FT601_CROP_H - 1)) {
            ++off;
            ++resyncs_;
            continue;
        }
        if (pending_.size() - off < (size_t)FT601_LINE_BYTES) break;

        if (frame_idx != cur_frame_) start_frame(frame_idx);
        if (line != expected_line_) {
            ++gaps_;
            frame_bad_ = true;
        }
        expected_line_ = line + 1;
        if (flags & FLAG_OVERRUN) {
            ++overruns_;
            frame_bad_ = true;
        }
        if (seen_[line]) frame_bad_ = true;
        else seen_[line] = 1;
        std::memcpy(build_.data() + (size_t)line * FT601_LINE_PAYLOAD,
                    p + 16, FT601_LINE_PAYLOAD);
        off += FT601_LINE_BYTES;
        if (eolf) finish_frame();
    }
    if (off) pending_.erase(pending_.begin(), pending_.begin() + (ptrdiff_t)off);
}
