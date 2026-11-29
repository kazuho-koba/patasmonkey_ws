#!/usr/bin/env bash
# GNSS UTC→Core/記録→初期化完了後の操縦を登録する。登録時にはUGVを起動しない。
# 正版は開発PCのソース。Jetsonへ通常デプロイ/build後にrootで登録する。
set -euo pipefail
[[ "$EUID" -eq 0 ]] || { echo 'sudoで実行してください' >&2; exit 1; }
# 権限を持つサービスはsystem Pythonの-Iで個人環境を除外する。登録前も同じ条件で
# 依存を確認し、設定変更後のimport失敗でCoreを起動不能にしない。
if ! /usr/bin/python3 -I -c 'import serial; import yaml'; then
    echo 'GNSS起動サービス用のsystem Python依存が不足しています。登録は行いません。' >&2
    echo 'sudo apt-get install python3-serial python3-yaml を実行してから再登録してください。' >&2
    exit 1
fi
# ユーザー全体への権限追加はせず、このserviceにだけdialoutを補助groupとして与える。
id nvidia >/dev/null
getent group nvidia >/dev/null
getent group dialout >/dev/null
startup_workspace="${1:-/home/nvidia/patasmonkey_ws}"
for unit in start-pm.service pm-mission-bag.service pm-debug-bag.service pm-vehicle-control.service pm-gnss-clock.service pm-gnss-discipline.service pm-gnss-chrony.service; do
    state="$(systemctl is-active "$unit" || true)"
    case "$state" in active|activating|deactivating)
        echo "$unit が稼働中です。正常停止後に登録してください" >&2; exit 1;;
    esac
done
startup_module="$startup_workspace/src/pm_robot_manager/pm_robot_manager/gnss_clock.py"
startup_config="$startup_workspace/install/pm_config/share/pm_config/config/ublox_f9p.yaml"
startup_policy="$startup_workspace/install/pm_robot_manager/share/pm_robot_manager/config/gnss_startup.yaml"
[[ -f "$startup_policy" ]] || { echo 'GNSS起動方針のYAMLをbuildしてください' >&2; exit 1; }
[[ -f "$startup_module" && -f "$startup_config" ]] || { echo 'ソースとpm_configを確認してください' >&2; exit 1; }
[[ -f "$startup_workspace/install/pm_robot_manager/lib/pm_robot_manager/startup_readiness" ]] || {
    echo 'pm_control・pm_robot_manager・pm_bringupをビルドしてください' >&2; exit 1;
}
startup_backup="/var/backups/pm-gnss-startup/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$startup_backup"
for item in /etc/systemd/system/{start-pm.service.d,pm-mission-bag.service.d,nvrtc-sync-boot.service.d,pm-gnss-clock.service} /usr/local/libexec/pm_gnss_clock.py; do
    if [[ -e "$item" ]]; then cp -a --parents "$item" "$startup_backup/"; fi
done
systemctl is-enabled systemd-timesyncd.service > "$startup_backup/timesyncd-enabled.txt" || true
systemctl is-active systemd-timesyncd.service > "$startup_backup/timesyncd-active.txt" || true
timedatectl show -p Timezone --value > "$startup_backup/timezone.txt"
install -D -m 0644 "$startup_module" /usr/local/libexec/pm_gnss_clock.py
mkdir -p /etc/systemd/system/{start-pm.service.d,pm-mission-bag.service.d,nvrtc-sync-boot.service.d}
cat > /etc/systemd/system/pm-gnss-clock.service <<EOF
[Unit]
Description=Patasmonkey GNSS UTC bootstrap before ROS
Before=start-pm.service pm-mission-bag.service
After=nvrtc-sync-boot.service
[Service]
Type=oneshot
User=nvidia
Group=nvidia
SupplementaryGroups=dialout
Environment=HOME=/home/nvidia
# 時計変更だけを許可する。Python実行ファイル全体へのsetcapやsudo権限追加はしない。
CapabilityBoundingSet=CAP_SYS_TIME
AmbientCapabilities=CAP_SYS_TIME
NoNewPrivileges=yes
# 設定済み証拠だけを所有者専用のruntime directoryへ書き込む。
RuntimeDirectory=pm-gnss-clock
RuntimeDirectoryMode=0700
ProtectSystem=strict
ProtectHome=read-only
ReadWritePaths=/run/pm-gnss-clock
ExecStart=/usr/bin/python3 -I /usr/local/libexec/pm_gnss_clock.py --config $startup_config --startup-config $startup_policy
TimeoutStartSec=infinity
RemainAfterExit=yes
EOF
# RTC版が過去に登録済みの場合だけ、そのCore依存を差替える。無関係なdrop-inは残す。
for unit in start-pm.service pm-mission-bag.service; do
    rm -f "/etc/systemd/system/$unit.d/pm-clock.conf"
    cat > "/etc/systemd/system/$unit.d/pm-gnss-clock.conf" <<'EOF'
[Unit]
Requires=pm-gnss-clock.service
After=pm-gnss-clock.service
EOF
done
cat > /etc/systemd/system/nvrtc-sync-boot.service.d/pm-gnss-clock.conf <<'EOF'
[Service]
ExecStart=
ExecStart=/bin/true
EOF
# 外部NTPによる再stepを避ける。直接UTC設定はboot時だけ。任意の継続補正は
# install_jetson_gnss_discipline.shで別途登録する専用chronyのslewに限定する。
# chrony導入時にtimesyncd packageが外れていても登録を中断しない。
if systemctl cat systemd-timesyncd.service >/dev/null 2>&1; then
    systemctl disable --now systemd-timesyncd.service
fi
if systemctl list-unit-files pm-rtc-save.timer --no-legend | grep -q pm-rtc-save.timer; then
    systemctl disable --now pm-rtc-save.timer
fi
timedatectl set-timezone Asia/Tokyo
systemctl daemon-reload
systemd-analyze verify /etc/systemd/system/pm-gnss-clock.service /etc/systemd/system/start-pm.service /etc/systemd/system/pm-mission-bag.service
# enableだけを行う。初期化待ち中に電源が切られないよう、実機試験は別途行う。
systemctl enable start-pm.service pm-robot-manager.service pm-mission-bag.service pm-vehicle-control.service
echo "GNSS起動設定を登録しました。UGVは起動していません。バックアップ: $startup_backup"
