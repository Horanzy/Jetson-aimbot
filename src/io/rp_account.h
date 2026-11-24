// ============================================================================
//  rp_account.h — PS5 遥控游玩 (-M rp) 的配对凭据文件读写与校验
//
//  文件格式 (默认 run/rp-account, 权限 0600, 不进版本库):
//    key=value 逐行文本 (# 注释与空行忽略, 容忍 CRLF):
//      host       — PS5 局域网 IP / 主机名 (非空, 无空白/控制符/斜杠, < 256 字节)
//      account_id — PSN Account-ID (8 字节, Base64 编码)
//      regist_key — 配对注册密钥 (16 字节, 32 位十六进制)
//      morning    — 配对会话密钥 (16 字节, 32 位十六进制)
//      name       — 可选人类可读标签
//      iface      — 可选绑定有线网卡名 (如 enP8p1s0; 留空 = 自动检测物理有线以太网)
//    未知键、重复键、缺项或格式错误一律拒绝, 不静默忽略。
// ============================================================================

#pragma once

#include <array>
#include <cstdint>
#include <string>

struct RpAccount {
    std::string host;
    std::array<uint8_t, 8>  account_id{};
    std::array<uint8_t, 16> regist_key{};
    std::array<uint8_t, 16> morning{};
    std::string name;
    std::string iface;
};

bool rp_valid_host(const std::string& host);
bool rp_valid_iface(const std::string& iface);
bool rp_is_wireless_iface(const std::string& iface);
std::string rp_find_wired_iface(std::string* err = nullptr);

bool rp_base64_decode_8(const std::string& b64, uint8_t out[8]);
std::string rp_base64_encode_8(const uint8_t in[8]);

bool rp_hex_decode_16(const std::string& hex, uint8_t out[16]);
std::string rp_hex_encode_16(const uint8_t in[16]);

bool rp_account_load(const std::string& path, RpAccount& out, std::string* err = nullptr);
bool rp_account_save(const std::string& path, const RpAccount& acc, std::string* err = nullptr);
