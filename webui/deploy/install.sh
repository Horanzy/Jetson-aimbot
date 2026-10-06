#!/bin/bash
# ==============================================================================
#  安装/更新 WebUI 的 systemd 服务 (在 Jetson 上以 root 运行一次)。
#  路径从脚本自身位置解析 — 部署目录改名/移动后重跑一次本脚本即可。
# ==============================================================================
set -e
WEBUI_DIR="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
SERVICE=aimbot-webui
PY="${PY:-python3}"

echo "WebUI 目录: $WEBUI_DIR"

# ---- 依赖 (联网时直接装; 离线见 webui/README.md 的 wheels 方式) ----
if ! "$PY" -c "import fastapi, uvicorn, websockets" 2>/dev/null; then
    echo "[依赖] 缺 fastapi/uvicorn/websockets, 尝试 pip 安装…"
    "$PY" -m pip install -r "$WEBUI_DIR/requirements.txt" \
        || { echo "✗ pip 安装失败。若系统提示 externally-managed, 参考 webui/README.md "
             echo "  (离线 wheels / venv) 手动安装后重跑本脚本。"; exit 1; }
fi

# ---- 生成 unit (User=root 是刻意的, 理由见 webui/README.md 权限模型一节) ----
cat > /etc/systemd/system/$SERVICE.service <<EOF
[Unit]
Description=aimbot WebUI (Jetson aimbot management panel)
# 排序只要求 network.target (弱前提): 本服务只**监听** 0.0.0.0, 通配绑定不需要任何
#   已配置的地址、也不需要任何上游可达 —— network-online.target 等的是
#   NetworkManager-wait-online, 即"地址配好且能上网"的强前提: 板端 journal 里
#   network.target 10.3s 就绪, 而 wait-online 自己等满 60s 才失败、面板的起点被
#   推到 70.3s。弱前提是本服务的正确形状: 它既不消费网络也不依赖上游。
After=network.target
Wants=network.target

[Service]
Type=simple
User=root
WorkingDirectory=$WEBUI_DIR
ExecStart=$PY $WEBUI_DIR/server.py
Restart=on-failure
RestartSec=3
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable $SERVICE.service
systemctl restart $SERVICE.service
sleep 1
systemctl --no-pager -l status $SERVICE.service | head -n 10 || true

echo
echo "✅ 安装完成: sudo systemctl {status|restart|stop} $SERVICE"
echo "   日志:   journalctl -u $SERVICE -f   (token 打印在启动横幅里)"
echo "   浏览器: http://<jetson-ip>/?token=<token>"
