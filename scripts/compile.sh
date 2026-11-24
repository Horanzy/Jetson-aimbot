#! /bin/bash
# ==============================================================================
#  编译脚本 — 在 Jetson 上执行, 产物输出到 <根目录>/bin/
#  路径相对脚本自身解析, 与部署位置无关。
#  模块结构: main (入口) + core/ (共享状态/控制律/估计器/标定/TRT 辅助)
#            + io/ (采集/鼠标输入与 USB 输出/热参); 逐编译单元编译到 build/ 再链接。
# ==============================================================================
set -e
ROOT="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
SRC="$ROOT/src"
BUILD="$ROOT/build"
BIN="$ROOT/bin"
mkdir -p "$BUILD" "$BIN"

NVCC=/usr/local/cuda/bin/nvcc
NVCC_FLAGS="-O3 -DNDEBUG -std=c++17 --use_fast_math"

# ---- vendored libchiaki + bundled libcurl (-M rp 静态链接; 内容哈希 stamp 守卫) ----
CHIAKI_SRC="$ROOT/third_party/chiaki-ng"
CHIAKI_BUILD="$BUILD/chiaki"
CHIAKI_STAMP="$CHIAKI_BUILD/.stamp"
CHIAKI_CMAKE_FLAGS="-DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DCMAKE_C_FLAGS=-std=gnu11 \
  -DBUILD_SHARED_LIBS=OFF \
  -DCHIAKI_ENABLE_GUI=OFF -DCHIAKI_ENABLE_CLI=OFF -DCHIAKI_ENABLE_TESTS=OFF \
  -DCHIAKI_ENABLE_ANDROID=OFF -DCHIAKI_ENABLE_BOREALIS=OFF \
  -DCHIAKI_ENABLE_SETSU=OFF -DCHIAKI_ENABLE_STEAMDECK_NATIVE=OFF \
  -DCHIAKI_ENABLE_FFMPEG_DECODER=OFF -DCHIAKI_ENABLE_PI_DECODER=OFF \
  -DCHIAKI_LIB_ENABLE_OPUS=OFF -DCHIAKI_ENABLE_SPEEX=OFF \
  -DCHIAKI_ENABLE_STEAM_SHORTCUT=OFF \
  -DCHIAKI_USE_SYSTEM_CURL=OFF \
  -DCURL_USE_OPENSSL=ON -DCURL_USE_LIBPSL=OFF -DCURL_USE_LIBSSH2=OFF \
  -DCURL_USE_LIBSSH=OFF -DCURL_USE_GSSAPI=OFF -DCURL_ZLIB=OFF \
  -DCURL_BROTLI=OFF -DCURL_ZSTD=OFF -DUSE_LIBIDN2=OFF \
  -DCHIAKI_USE_SYSTEM_NANOPB=OFF -DCHIAKI_USE_SYSTEM_JERASURE=OFF"

CHIAKI_HASH="$(
  {
    printf '%s\n' "$CHIAKI_CMAKE_FLAGS"
    find "$CHIAKI_SRC" -type f ! -path '*/.git/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum
  } | sha256sum | awk '{print $1}'
)"

if [ ! -f "$CHIAKI_STAMP" ] || [ "$(cat "$CHIAKI_STAMP" 2>/dev/null)" != "$CHIAKI_HASH" ] \
   || [ ! -f "$CHIAKI_BUILD/lib/libchiaki.a" ]; then
    echo "→ 构建 libchiaki ($CHIAKI_BUILD)"
    cmake -S "$CHIAKI_SRC" -B "$CHIAKI_BUILD" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
      -DCMAKE_C_FLAGS="-O3 -DNDEBUG -std=gnu11" \
      -DBUILD_SHARED_LIBS=OFF \
      -DCHIAKI_ENABLE_GUI=OFF -DCHIAKI_ENABLE_CLI=OFF -DCHIAKI_ENABLE_TESTS=OFF \
      -DCHIAKI_ENABLE_ANDROID=OFF -DCHIAKI_ENABLE_BOREALIS=OFF \
      -DCHIAKI_ENABLE_SETSU=OFF -DCHIAKI_ENABLE_STEAMDECK_NATIVE=OFF \
      -DCHIAKI_ENABLE_FFMPEG_DECODER=OFF -DCHIAKI_ENABLE_PI_DECODER=OFF \
      -DCHIAKI_LIB_ENABLE_OPUS=OFF -DCHIAKI_ENABLE_SPEEX=OFF \
      -DCHIAKI_ENABLE_STEAM_SHORTCUT=OFF \
      -DCHIAKI_USE_SYSTEM_CURL=OFF \
      -DCURL_USE_OPENSSL=ON -DCURL_USE_LIBPSL=OFF -DCURL_USE_LIBSSH2=OFF \
      -DCURL_USE_LIBSSH=OFF -DCURL_USE_GSSAPI=OFF -DCURL_ZLIB=OFF \
      -DCURL_BROTLI=OFF -DCURL_ZSTD=OFF -DUSE_LIBIDN2=OFF \
      -DCHIAKI_USE_SYSTEM_NANOPB=OFF -DCHIAKI_USE_SYSTEM_JERASURE=OFF
    cmake --build "$CHIAKI_BUILD" --target chiaki-lib -j"$(nproc)"
    printf '%s\n' "$CHIAKI_HASH" > "$CHIAKI_STAMP"
else
    echo "✅ libchiaki 内容未变, 复用 $CHIAKI_BUILD"
fi

CHIAKI_ARCHIVES="$(find "$CHIAKI_BUILD" -name '*.a' | sort | tr '\n' ' ')"
CHIAKI_NVCC_LIBS="-Xlinker --start-group $CHIAKI_ARCHIVES -Xlinker --end-group -lssl -lcrypto -ljson-c -lminiupnpc -levent -lm"
CHIAKI_CXX_LIBS="-Wl,--start-group $CHIAKI_ARCHIVES -Wl,--end-group -lssl -lcrypto -ljson-c -lminiupnpc -levent -lm"

INCLUDES="-I$SRC -I$CHIAKI_SRC/lib/include -I$CHIAKI_BUILD/lib/include -I/usr/include/opencv4 -I/usr/local/cuda/include -I/usr/local/include"
LIBS="-L/usr/local/cuda/lib64 -L/usr/lib/aarch64-linux-gnu -ldl $CHIAKI_NVCC_LIBS"
OCV="-lopencv_core -lopencv_videoio -lopencv_highgui -lopencv_imgproc -lopencv_video"
TRT="-lnvinfer -lnvinfer_plugin -lcudart -Xcompiler -pthread"

# 模块清单 = src/ 下的全部编译单元 (main.cu 与 core/io 各 .cu 逐一对应)
MODULES="main \
         core/control core/estimator core/calib core/trt core/state core/proc_util \
         io/capture io/hid_mouse io/usbraw io/hotctl io/calib_run io/pad_input io/pad_output \
         io/pad_xinput io/pad_p5g io/pad_rp io/rp_account io/ft601_protocol io/ft601_capture"

OBJS=""
for m in $MODULES; do
    obj="$BUILD/$(echo "$m" | tr '/' '_').o"
    # shellcheck disable=SC2086
    $NVCC -c "$SRC/$m.cu" $NVCC_FLAGS $INCLUDES -o "$obj"
    OBJS="$OBJS $obj"
done

# 链接: 控制律 ff_pi_acc + 可选训练数据采集 (截图写盘需要 imgcodecs)
# shellcheck disable=SC2086
$NVCC $OBJS $LIBS $OCV -lopencv_imgcodecs $TRT -o "$BIN/aimbot"

# 控制拍单测 (拉枪速度倍率 spd 的落点): spd=100 即基线 (1 count = 1 px), 逐轴独立,
#   ADS 键按住那一拍整套切换 + g_ads_down 导出, 注入换算/在飞补偿/估计器自身运动
#   补偿共用同一份逐轴有效灵敏度 (含随 spd 成比例变化), spd_clamp 的夹取带,
#   热参路径 (spdx 下一拍生效 / 非法值被拒绝) — 链接除 main.o 外的模块对象并执行,
#   断言失败 (退出码非 0) 时 set -e 终止整个编译。
# shellcheck disable=SC2086
$NVCC -c "$SRC/core/control_test.cu" $NVCC_FLAGS $INCLUDES -o "$BUILD/control_test.o"
CONTROL_TEST_OBJS=$(printf '%s\n' $OBJS | grep -v "build/main.o" | tr '\n' ' ')
# shellcheck disable=SC2086
$NVCC "$BUILD/control_test.o" $CONTROL_TEST_OBJS $LIBS $OCV -lopencv_imgcodecs $TRT \
    -o "$BUILD/control_test"
"$BUILD/control_test"

# 手柄模式单测 (输入映射 8→16 位 / 注入合并几何 / 账本与发布点契约 / XInput 与
#   P5G 两条线格式及设备字节 / P5G 认证状态机与签名流水线): 与控制拍单测同一链接
#   方式 (除 main.o 外的模块对象), 断言失败即 set -e 终止整个编译。
# shellcheck disable=SC2086
$NVCC -c "$SRC/io/pad_test.cu" $NVCC_FLAGS $INCLUDES -o "$BUILD/pad_test.o"
# shellcheck disable=SC2086
$NVCC "$BUILD/pad_test.o" $CONTROL_TEST_OBJS $LIBS $OCV -lopencv_imgcodecs $TRT \
    -o "$BUILD/pad_test"
"$BUILD/pad_test"

# 标定单测 (采样几何与块统计 / 一维投影与二维块相关的对照 / 状态机 / 合成闭环 e2e 的
#   偏差与散度 / 不可测的诚实性): 同一链接方式, 断言失败即终止整个编译。
# shellcheck disable=SC2086
$NVCC -c "$SRC/core/calib_test.cu" $NVCC_FLAGS $INCLUDES -o "$BUILD/calib_test.o"
# shellcheck disable=SC2086
$NVCC "$BUILD/calib_test.o" $CONTROL_TEST_OBJS $LIBS $OCV -lopencv_imgcodecs $TRT \
    -o "$BUILD/calib_test"
"$BUILD/calib_test"

# FT601 采集卡协议单测 (线包解析/任意分包/重同步/完整帧判定 + packed YUV42210
#   → BGR 的 BT.709 limited 定点转换): 纯数据, 不打开 USB 设备; 同一链接方式,
#   断言失败即终止整个编译。
# shellcheck disable=SC2086
$NVCC -c "$SRC/io/ft601_test.cu" $NVCC_FLAGS $INCLUDES -o "$BUILD/ft601_test.o"
# shellcheck disable=SC2086
$NVCC "$BUILD/ft601_test.o" $CONTROL_TEST_OBJS $LIBS $OCV -lopencv_imgcodecs $TRT     -o "$BUILD/ft601_test"
"$BUILD/ft601_test"

# RP 模式单测 (pad_rp_map 全 16 位黄金映射与摇杆直通 / rp_account 往返、0600、CRLF 与
#   逐项拒绝 / 常量推导与仅有线约束): 同一链接方式, 断言失败即终止整个编译。
# shellcheck disable=SC2086
$NVCC -c "$SRC/io/rp_test.cu" $NVCC_FLAGS $INCLUDES -o "$BUILD/rp_test.o"
# shellcheck disable=SC2086
$NVCC "$BUILD/rp_test.o" $CONTROL_TEST_OBJS $LIBS $OCV -lopencv_imgcodecs $TRT -o "$BUILD/rp_test"
"$BUILD/rp_test"

# PS5 遥控游玩配对与连通探针 (只构建不执行):
# shellcheck disable=SC2086
g++ -c "$ROOT/scripts/test/rp_regist.cpp" -O3 -DNDEBUG -std=c++17 -I"$SRC" -I"$CHIAKI_SRC/lib/include" -I"$CHIAKI_BUILD/lib/include" -o "$BUILD/rp_regist.o"
# shellcheck disable=SC2086
g++ "$BUILD/rp_regist.o" "$BUILD/io_rp_account.o" $CHIAKI_CXX_LIBS -pthread -o "$BUILD/rp_regist"

echo "✅ 编译完成 → $BIN (含五个单测 + build/rp_regist)"
