// ============================================================================
//  ft601_test — build/ft601_test 单测 (compile.sh 构建并执行):
//    [1] -d 值识别 ("ft601" 大小写不敏感; UVC 路径不命中)
//    [2] packed YUV42210 → BGR 的 BT.709 limited 定点转换 (黑/白/中灰/红)
//    [3] 行包组装: 任意分包边界、状态包/垃圾前缀重同步、640 行齐全才成帧
//    [4] 不完整帧: 缺行、OVERRUN、重复行都被拒绝 (dropped 计数)
//    [5] 跨帧/乱序: 帧号中途变化或行号乱序不得拼成一帧; 前一帧残缺时下一完整帧仍可取
//  纯数据, 不打开 USB 设备。
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include <cuda_fp16.h>
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>

#include "core/trt.h"
#include "io/ft601_protocol.h"

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::printf("  ✗ 第 %d 行: %s\n", __LINE__, #cond); ++g_fail; } } while (0)

static void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void pack_yuv(uint16_t cb, uint16_t y0, uint16_t y1, uint16_t cr, uint8_t out[5]) {
    const uint64_t v = (uint64_t)(cb & 0x3FF) | ((uint64_t)(y0 & 0x3FF) << 10) |
                       ((uint64_t)(y1 & 0x3FF) << 20) | ((uint64_t)(cr & 0x3FF) << 30);
    for (int i = 0; i < 5; ++i) out[i] = (uint8_t)(v >> (8 * i));
}

static std::vector<uint8_t> line_packet(uint32_t frame, uint16_t line, bool overrun,
                                        const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> p(16 + FT601_LINE_PAYLOAD, 0);
    put32(p.data(), frame);
    put32(p.data() + 4, (uint32_t)line);
    uint8_t flags = (line == FT601_CROP_H - 1 ? 0x01 : 0x00) | (overrun ? 0x02 : 0x00);
    p[8] = (uint8_t)(flags | (5u << 2));        // typ=0, fmt=5
    p[9] = 0xC2; p[10] = 0x51; p[11] = 0xA5;
    std::memcpy(p.data() + 16, payload.data(), FT601_LINE_PAYLOAD);
    return p;
}

static std::vector<uint8_t> payload_for(uint16_t line) {
    std::vector<uint8_t> p(FT601_LINE_PAYLOAD);
    for (int i = 0; i < FT601_LINE_PAYLOAD; ++i)
        p[(size_t)i] = (uint8_t)((line * 7 + i) & 0xFF);
    return p;
}

static std::vector<uint8_t> full_frame(uint32_t frame, bool overrun_line = false,
                                       int skip_line = -1, int dup_line = -1) {
    std::vector<uint8_t> out;
    out.reserve((size_t)FT601_LINE_BYTES * FT601_CROP_H);
    for (int line = 0; line < FT601_CROP_H; ++line) {
        if (line == skip_line) continue;
        const bool ov = overrun_line && line == 17;
        auto p = line_packet(frame, (uint16_t)line, ov, payload_for((uint16_t)line));
        out.insert(out.end(), p.begin(), p.end());
        if (line == dup_line) out.insert(out.end(), p.begin(), p.end());
    }
    return out;
}

static void feed_chunked(Ft601LineAssembler& a, const std::vector<uint8_t>& data,
                         size_t chunk) {
    for (size_t off = 0; off < data.size(); off += chunk) {
        const size_t n = std::min(chunk, data.size() - off);
        a.feed(data.data() + off, n);
    }
}

static void test_source_name() {
    std::printf("[1] -d 值识别\n");
    CHECK(ft601_is_source("ft601"));
    CHECK(ft601_is_source("FT601"));
    CHECK(!ft601_is_source(""));
    CHECK(!ft601_is_source("/dev/video0"));
    CHECK(!ft601_is_source("Hagibis"));
}

static void test_convert() {
    std::printf("[2] packed YUV42210 → BGR (BT.709 limited)\n");
    uint8_t raw[5];
    cv::Mat bgr;

    pack_yuv(512, 64, 64, 512, raw);
    ft601_yuv42210_to_bgr(raw, 2, 1, bgr);
    CHECK(bgr.cols == 2 && bgr.rows == 1);
    CHECK(bgr.at<cv::Vec3b>(0, 0) == cv::Vec3b(0, 0, 0));
    CHECK(bgr.at<cv::Vec3b>(0, 1) == cv::Vec3b(0, 0, 0));

    pack_yuv(512, 940, 940, 512, raw);
    ft601_yuv42210_to_bgr(raw, 2, 1, bgr);
    CHECK(bgr.at<cv::Vec3b>(0, 0) == cv::Vec3b(255, 255, 255));

    pack_yuv(512, 512, 512, 512, raw);
    ft601_yuv42210_to_bgr(raw, 2, 1, bgr);
    const int mid = bgr.at<cv::Vec3b>(0, 0)[0];
    CHECK(mid >= 129 && mid <= 131);            // (512-64)*255/876 = 130.4

    pack_yuv(512, 512, 512, 800, raw);
    ft601_yuv42210_to_bgr(raw, 2, 1, bgr);
    const cv::Vec3b red = bgr.at<cv::Vec3b>(0, 0);
    CHECK(red[2] > 240);                        // R
    CHECK(red[1] < 120);                        // G
    CHECK(red[0] > 100 && red[0] < 170);        // B
}

static void test_assembler() {
    std::printf("[3] 行包组装 / 分包 / 重同步\n");
    std::vector<std::vector<uint8_t>> got;
    Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
        got.emplace_back(d, d + n);
    });

    const auto frame = full_frame(7);
    feed_chunked(a, frame, 777);
    CHECK(got.size() == 1);
    CHECK(a.frames() == 1 && a.dropped() == 0);
    if (got.size() == 1) {
        CHECK(got[0].size() == (size_t)FT601_FRAME_BYTES);
        for (int line : {0, 1, 319, 639}) {
            const auto p = payload_for((uint16_t)line);
            CHECK(got[0][(size_t)line * FT601_LINE_PAYLOAD] == p[0]);
            CHECK(got[0][(size_t)line * FT601_LINE_PAYLOAD + FT601_LINE_PAYLOAD - 1] ==
                  p[FT601_LINE_PAYLOAD - 1]);
        }
    }

    std::vector<std::vector<uint8_t>> got2;
    Ft601LineAssembler b([&](const uint8_t* d, size_t n) {
        got2.emplace_back(d, d + n);
    });
    // STATUS 包 + 3 字节垃圾 + 完整帧: 解析器应在任意字节边界重同步
    std::vector<uint8_t> stream(16, 0);
    put32(stream.data() + 4, 0xFFFF);
    stream[8] = (uint8_t)(0x01 | (1u << 5));     // typ=1, EOLF
    stream[9] = 0xC2; stream[10] = 0x51; stream[11] = 0xA5;
    stream.insert(stream.end(), {0x00, 0x7F, 0x33});
    const auto f2 = full_frame(9);
    stream.insert(stream.end(), f2.begin(), f2.end());
    feed_chunked(b, stream, 333);
    CHECK(got2.size() == 1);
    CHECK(b.frames() == 1);
    CHECK(b.resyncs() > 0);
}

static void test_no_stitching() {
    std::printf("[5] 跨帧/乱序不拼接\n");
    {
        // 帧 1 的前 320 行 + 帧 2 的后 320 行 (帧号在 320 处变): 不得拼成一帧
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        for (int line = 0; line < 320; ++line) {
            auto p = line_packet(1, (uint16_t)line, false, payload_for((uint16_t)line));
            a.feed(p.data(), p.size());
        }
        for (int line = 320; line < FT601_CROP_H; ++line) {
            auto p = line_packet(2, (uint16_t)line, false, payload_for((uint16_t)line));
            a.feed(p.data(), p.size());
        }
        CHECK(got.empty());
        CHECK(a.frames() == 0 && a.dropped() >= 1);
    }
    {
        // 帧 1 缺后半, 帧 2 从行 0 完整开始: 只能得到帧 2, 且首尾字节是帧 2 的
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        for (int line = 0; line < 320; ++line) {
            auto p = line_packet(3, (uint16_t)line, false, payload_for((uint16_t)line));
            a.feed(p.data(), p.size());
        }
        const auto b = full_frame(4);
        feed_chunked(a, b, 1000);
        CHECK(got.size() == 1);
        CHECK(a.frames() == 1 && a.dropped() >= 1);
        if (got.size() == 1) {
            const auto p0 = payload_for(0);
            const auto p639 = payload_for(FT601_CROP_H - 1);
            CHECK(got[0][0] == p0[0]);
            CHECK(got[0][(size_t)(FT601_CROP_H - 1) * FT601_LINE_PAYLOAD] == p639[0]);
        }
    }
    {
        // 行号乱序 (0,2,1,...): 整帧判坏
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        auto p0 = line_packet(5, 0, false, payload_for(0));
        auto p2 = line_packet(5, 2, false, payload_for(2));
        auto p1 = line_packet(5, 1, false, payload_for(1));
        a.feed(p0.data(), p0.size());
        a.feed(p2.data(), p2.size());
        a.feed(p1.data(), p1.size());
        for (int line = 3; line < FT601_CROP_H; ++line) {
            auto p = line_packet(5, (uint16_t)line, false, payload_for((uint16_t)line));
            a.feed(p.data(), p.size());
        }
        CHECK(got.empty());
        CHECK(a.frames() == 0 && a.dropped() >= 1 && a.gaps() >= 1);
    }
}

static void test_incomplete() {
    std::printf("[4] 不完整帧拒绝\n");
    {
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        feed_chunked(a, full_frame(1, false, 123), 1616);
        CHECK(got.empty());
        CHECK(a.frames() == 0 && a.dropped() >= 1 && a.gaps() >= 1);
    }
    {
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        feed_chunked(a, full_frame(2, true), 1616);
        CHECK(got.empty());
        CHECK(a.frames() == 0 && a.dropped() >= 1 && a.overruns() >= 1);
    }
    {
        std::vector<std::vector<uint8_t>> got;
        Ft601LineAssembler a([&](const uint8_t* d, size_t n) {
            got.emplace_back(d, d + n);
        });
        feed_chunked(a, full_frame(3, false, -1, 200), 1616);
        CHECK(got.empty());
        CHECK(a.frames() == 0 && a.dropped() >= 1);
    }
}

static void test_cuda_preprocess() {
    std::printf("[6] CUDA YUV42210 → RGB CHW 与 CPU 逐位一致性 (640 float + 416 half)\n");
    std::vector<uint8_t> yuv(FT601_FRAME_BYTES);
    for (int y = 0; y < FT601_CROP_H; ++y) {
        for (int x = 0; x < FT601_CROP_W; x += 2) {
            const int idx = (y * FT601_CROP_W + x) >> 1;
            const uint16_t cb = (uint16_t)((idx * 17) & 0x3FF);
            const uint16_t y0 = (uint16_t)((idx * 7) & 0x3FF);
            const uint16_t y1 = (uint16_t)((idx * 13 + 31) & 0x3FF);
            const uint16_t cr = (uint16_t)((idx * 23 + 9) & 0x3FF);
            pack_yuv(cb, y0, y1, cr, yuv.data() + (size_t)idx * 5);
        }
    }

    cv::Mat ref_bgr;
    ft601_yuv42210_to_bgr(yuv.data(), FT601_CROP_W, FT601_CROP_H, ref_bgr);

    void *d_yuv = nullptr, *d_out_f = nullptr, *d_out_h = nullptr;
    CHECK_CUDA(cudaMalloc(&d_yuv, FT601_FRAME_BYTES));
    CHECK_CUDA(cudaMemcpy(d_yuv, yuv.data(), FT601_FRAME_BYTES, cudaMemcpyHostToDevice));
    cudaStream_t stream;
    CHECK_CUDA(cudaStreamCreate(&stream));

    // (a) 640×640 float 整幅
    const int n640 = FT601_CROP_W * FT601_CROP_H;
    CHECK_CUDA(cudaMalloc(&d_out_f, (size_t)3 * n640 * sizeof(float)));
    launchPreprocessFt601Yuv42210((const uint8_t*)d_yuv, d_out_f,
                                  FT601_CROP_W, 0, 0, FT601_CROP_W, FT601_CROP_H,
                                  true, stream);
    std::vector<float> h_f((size_t)3 * n640);
    CHECK_CUDA(cudaMemcpyAsync(h_f.data(), d_out_f, h_f.size() * sizeof(float),
                               cudaMemcpyDeviceToHost, stream));
    CHECK_CUDA(cudaStreamSynchronize(stream));
    float max_err_f = 0.0f;
    for (int oy = 0; oy < FT601_CROP_H; ++oy) {
        for (int ox = 0; ox < FT601_CROP_W; ++ox) {
            const cv::Vec3b px = ref_bgr.at<cv::Vec3b>(oy, ox);
            const int i = oy * FT601_CROP_W + ox;
            max_err_f = std::max(max_err_f, std::fabs(h_f[i] - px[2] / 255.0f));
            max_err_f = std::max(max_err_f, std::fabs(h_f[n640 + i] - px[1] / 255.0f));
            max_err_f = std::max(max_err_f, std::fabs(h_f[2 * n640 + i] - px[0] / 255.0f));
        }
    }
    CHECK(max_err_f < 1e-6f);

    // (b) 416×416 half 居中裁切 (off_x=off_y=112)
    const int w416 = 416, h416 = 416, off = (FT601_CROP_W - w416) / 2;
    const int n416 = w416 * h416;
    CHECK_CUDA(cudaMalloc(&d_out_h, (size_t)3 * n416 * sizeof(__half)));
    launchPreprocessFt601Yuv42210((const uint8_t*)d_yuv, d_out_h,
                                  FT601_CROP_W, off, off, w416, h416,
                                  false, stream);
    std::vector<__half> h_h((size_t)3 * n416);
    CHECK_CUDA(cudaMemcpyAsync(h_h.data(), d_out_h, h_h.size() * sizeof(__half),
                               cudaMemcpyDeviceToHost, stream));
    CHECK_CUDA(cudaStreamSynchronize(stream));
    float max_err_h = 0.0f;
    for (int oy = 0; oy < h416; ++oy) {
        for (int ox = 0; ox < w416; ++ox) {
            const cv::Vec3b px = ref_bgr.at<cv::Vec3b>(off + oy, off + ox);
            const int i = oy * w416 + ox;
            max_err_h = std::max(max_err_h, std::fabs(__half2float(h_h[i]) - px[2] / 255.0f));
            max_err_h = std::max(max_err_h, std::fabs(__half2float(h_h[n416 + i]) - px[1] / 255.0f));
            max_err_h = std::max(max_err_h, std::fabs(__half2float(h_h[2 * n416 + i]) - px[0] / 255.0f));
        }
    }
    CHECK(max_err_h < 2e-3f);

    CHECK_CUDA(cudaStreamDestroy(stream));
    CHECK_CUDA(cudaFree(d_yuv));
    CHECK_CUDA(cudaFree(d_out_f));
    CHECK_CUDA(cudaFree(d_out_h));
}

int main() {
    test_source_name();
    test_convert();
    test_assembler();
    test_incomplete();
    test_no_stitching();
    test_cuda_preprocess();
    if (g_fail) {
        std::printf("❌ ft601_test: %d 处断言失败\n", g_fail);
        return 1;
    }
    std::printf("✅ ft601_test 全部通过\n");
    return 0;
}
