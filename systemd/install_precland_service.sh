#!/usr/bin/env bash
# 安裝 / 更新精準降落開機自動啟動：./systemd/install_precland_service.sh
# 移除：./systemd/install_precland_service.sh --uninstall
set -euo pipefail
cd "$(dirname "$0")"
if [ "${1:-}" = "--uninstall" ]; then
    sudo systemctl disable --now precland.service || true
    sudo rm -f /etc/systemd/system/precland.service
    sudo systemctl daemon-reload
    echo "已移除開機自動啟動"
    exit 0
fi
sudo install -m 644 precland.service /etc/systemd/system/precland.service
sudo systemctl daemon-reload
sudo systemctl enable precland.service
sudo systemctl restart precland.service
sleep 3
systemctl --no-pager --lines=5 status precland.service || true
echo "即時紀錄：journalctl -u precland -f"
