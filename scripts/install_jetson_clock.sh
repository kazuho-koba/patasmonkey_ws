#!/usr/bin/env bash
# 実時計を参照してUGVを起動する設定を登録する。UGVの開始・再起動は行わない。
# NVIDIA提供ファイルは直接編集せず、drop-inで無効RTCからの巻戻しを防ぐ。
set -euo pipefail
[[ "$EUID" -eq 0 ]] || { echo 'sudo bash scripts/install_jetson_clock.sh が必要です' >&2; exit 1; }
clock_source="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/src/pm_robot_manager/pm_robot_manager/rtc_clock.py"
[[ -f "$clock_source" ]] || { echo "ソースが見つかりません: $clock_source" >&2; exit 1; }
for unit in start-pm.service pm-mission-bag.service pm-vehicle-control.service; do
    state="$(systemctl is-active "$unit" || true)"
    case "$state" in active|activating|deactivating)
        echo "$unit が稼働中です。正常停止後に登録してください" >&2; exit 1;;
    esac
done
clock_backup="/var/backups/pm-rtc-clock/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$clock_backup"
for item in /etc/systemd/system/{nvrtc-sync-boot.service.d,nvrtc-sync-shutdown.service.d,start-pm.service.d,pm-mission-bag.service.d,pm-clock-ready.service,pm-rtc-save.service,pm-rtc-save.timer} /usr/local/libexec/pm_rtc_clock.py; do
    if [[ -e "$item" ]]; then cp -a --parents "$item" "$clock_backup/"; fi
done
install -D -m 0644 "$clock_source" /usr/local/libexec/pm_rtc_clock.py
mkdir -p /etc/systemd/system/{nvrtc-sync-boot.service.d,nvrtc-sync-shutdown.service.d,start-pm.service.d,pm-mission-bag.service.d}
cat > /etc/systemd/system/nvrtc-sync-boot.service.d/pm-clock.conf <<'EOF'
[Unit]
After=systemd-timesyncd.service
Before=pm-clock-ready.service
[Service]
ExecStart=
ExecStart=/usr/bin/python3 /usr/local/libexec/pm_rtc_clock.py restore
EOF
cat > /etc/systemd/system/nvrtc-sync-shutdown.service.d/pm-clock.conf <<'EOF'
[Service]
ExecStop=
ExecStop=/usr/bin/python3 /usr/local/libexec/pm_rtc_clock.py save
EOF
cat > /etc/systemd/system/pm-clock-ready.service <<'EOF'
[Unit]
Description=Validate RTC or NTP before Patasmonkey starts
Wants=nvrtc-sync-boot.service systemd-timesyncd.service
After=nvrtc-sync-boot.service systemd-timesyncd.service
Before=start-pm.service pm-mission-bag.service
[Service]
Type=oneshot
ExecStart=/usr/bin/python3 /usr/local/libexec/pm_rtc_clock.py wait --timeout 90
TimeoutStartSec=100
RemainAfterExit=yes
EOF
for unit in start-pm.service pm-mission-bag.service; do
    cat > "/etc/systemd/system/$unit.d/pm-clock.conf" <<'EOF'
[Unit]
Requires=pm-clock-ready.service
After=pm-clock-ready.service
EOF
done
cat > /etc/systemd/system/pm-rtc-save.service <<'EOF'
[Unit]
Description=Save NTP synchronized time to backup RTC
After=nvrtc-sync-boot.service systemd-timesyncd.service
[Service]
Type=oneshot
ExecStart=/usr/bin/python3 /usr/local/libexec/pm_rtc_clock.py save
EOF
cat > /etc/systemd/system/pm-rtc-save.timer <<'EOF'
[Unit]
Description=Periodically save synchronized time to backup RTC
[Timer]
OnBootSec=60
OnUnitActiveSec=60
Unit=pm-rtc-save.service
[Install]
WantedBy=timers.target
EOF
systemctl daemon-reload
# 同期済みなら今の正しい時刻を保存する。時計そのものは変更しない。
python3 /usr/local/libexec/pm_rtc_clock.py save
systemctl enable --now pm-rtc-save.timer
echo "登録完了。UGVは起動していません。バックアップ: $clock_backup"
echo '電源断でRTCが時刻を保持できるかは別途確認してください。'
