// ============================================================================
//  trt.cu — trt.h 的实现: Logger 实例, BGR→RGB CHW 预处理 CUDA kernel
//    (float/half 双版, 与其启动封装同编译单元, 免 -rdc) 与 NMS。
// ============================================================================

#include "core/trt.h"

#include <map>

#include <cuda_fp16.h>

Logger gLogger;

__global__ void preprocessFloatKernel(const uint8_t* __restrict__ bgr,
                                      float* __restrict__ out, int total) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    const float sc = 1.0f / 255.0f;
    int i3 = idx * 3;
    out[idx]           = bgr[i3+2] * sc;
    out[total + idx]   = bgr[i3+1] * sc;
    out[2*total + idx] = bgr[i3]   * sc;
}
__global__ void preprocessHalfKernel(const uint8_t* __restrict__ bgr,
                                     __half* __restrict__ out, int total) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    const float sc = 1.0f / 255.0f;
    int i3 = idx * 3;
    out[idx]           = __float2half(bgr[i3+2] * sc);
    out[total + idx]   = __float2half(bgr[i3+1] * sc);
    out[2*total + idx] = __float2half(bgr[i3]   * sc);
}
void launchPreprocess(const uint8_t* d_bgr, void* d_out, int w, int h,
                      bool is_float, cudaStream_t stream) {
    int total = w * h;
    int threads = 256, blocks = (total + threads - 1) / threads;
    if (is_float)
        preprocessFloatKernel<<<blocks, threads, 0, stream>>>(d_bgr, (float*)d_out, total);
    else
        preprocessHalfKernel<<<blocks, threads, 0, stream>>>(d_bgr, (__half*)d_out, total);
}

// 与 io/ft601_protocol.cu 的 YuvLut + BT.709 8.8 定点 (403/48/120/475) 逐位一致
__device__ __forceinline__ void decode_yuv42210_pixel(const uint8_t* __restrict__ yuv,
                                                      int src_w, int sx, int sy,
                                                      int& r, int& g, int& b) {
    const int pair_idx = (sy * src_w + sx) >> 1;
    const uint8_t* p = yuv + (size_t)pair_idx * 5;
    const uint64_t v = (uint64_t)p[0] | ((uint64_t)p[1] << 8) |
                       ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24) |
                       ((uint64_t)p[4] << 32);
    const int cb10 = (int)(v & 0x3FF);
    const int y10  = (int)((sx & 1) ? ((v >> 20) & 0x3FF) : ((v >> 10) & 0x3FF));
    const int cr10 = (int)((v >> 30) & 0x3FF);

    const int yd = y10 - 64;
    int yv = (yd <= 0) ? 0 : ((yd * 255 + 438) / 876);
    if (yv > 255) yv = 255;
    const int cbd = cb10 - 512;
    const int cb = (cbd >= 0) ? ((cbd * 255 + 448) / 896) : -((-cbd * 255 + 448) / 896);
    const int crd = cr10 - 512;
    const int cr = (crd >= 0) ? ((crd * 255 + 448) / 896) : -((-crd * 255 + 448) / 896);

    r = yv + ((cr * 403) >> 8);
    g = yv - ((cb * 48) >> 8) - ((cr * 120) >> 8);
    b = yv + ((cb * 475) >> 8);
    r = r < 0 ? 0 : (r > 255 ? 255 : r);
    g = g < 0 ? 0 : (g > 255 ? 255 : g);
    b = b < 0 ? 0 : (b > 255 ? 255 : b);
}

__global__ void preprocessFt601YuvFloatKernel(const uint8_t* __restrict__ yuv,
                                             float* __restrict__ out,
                                             int src_w, int off_x, int off_y,
                                             int w, int h) {
    const int total = w * h;
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    const int oy = idx / w, ox = idx - oy * w;
    int r, g, b;
    decode_yuv42210_pixel(yuv, src_w, off_x + ox, off_y + oy, r, g, b);
    const float sc = 1.0f / 255.0f;
    out[idx]             = r * sc;
    out[total + idx]     = g * sc;
    out[2 * total + idx] = b * sc;
}

__global__ void preprocessFt601YuvHalfKernel(const uint8_t* __restrict__ yuv,
                                            __half* __restrict__ out,
                                            int src_w, int off_x, int off_y,
                                            int w, int h) {
    const int total = w * h;
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    const int oy = idx / w, ox = idx - oy * w;
    int r, g, b;
    decode_yuv42210_pixel(yuv, src_w, off_x + ox, off_y + oy, r, g, b);
    const float sc = 1.0f / 255.0f;
    out[idx]             = __float2half(r * sc);
    out[total + idx]     = __float2half(g * sc);
    out[2 * total + idx] = __float2half(b * sc);
}

void launchPreprocessFt601Yuv42210(const uint8_t* d_yuv, void* d_out,
                                  int src_w, int off_x, int off_y, int w, int h,
                                  bool is_float, cudaStream_t stream) {
    const int total = w * h;
    const int threads = 256, blocks = (total + threads - 1) / threads;
    if (is_float)
        preprocessFt601YuvFloatKernel<<<blocks, threads, 0, stream>>>(
            d_yuv, (float*)d_out, src_w, off_x, off_y, w, h);
    else
        preprocessFt601YuvHalfKernel<<<blocks, threads, 0, stream>>>(
            d_yuv, (__half*)d_out, src_w, off_x, off_y, w, h);
}

static float iou(const Detection& a, const Detection& b) {
    float ax1=a.cx-a.w*.5f,ay1=a.cy-a.h*.5f,ax2=a.cx+a.w*.5f,ay2=a.cy+a.h*.5f;
    float bx1=b.cx-b.w*.5f,by1=b.cy-b.h*.5f,bx2=b.cx+b.w*.5f,by2=b.cy+b.h*.5f;
    float ix1=std::max(ax1,bx1),iy1=std::max(ay1,by1),ix2=std::min(ax2,bx2),iy2=std::min(ay2,by2);
    if (ix2<=ix1||iy2<=iy1) return 0;
    return (ix2-ix1)*(iy2-iy1)/(a.w*a.h+b.w*b.h-(ix2-ix1)*(iy2-iy1));
}
std::vector<Detection> nms(const std::vector<Detection>& dets, float thr) {
    std::vector<Detection> out;
    std::map<int,std::vector<Detection>> per;
    for (auto& d:dets) per[d.class_id].push_back(d);
    for (auto& [cls,ds]:per) {
        std::sort(ds.begin(),ds.end(),[](auto&a,auto&b){return a.conf>b.conf;});
        std::vector<bool> sup(ds.size(),false);
        for (size_t i=0;i<ds.size();++i) { if (sup[i]) continue; out.push_back(ds[i]);
            for (size_t j=i+1;j<ds.size();++j) if (!sup[j]&&iou(ds[i],ds[j])>thr) sup[j]=true; } }
    return out;
}
