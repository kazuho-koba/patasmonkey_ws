#!/usr/bin/env bash
# Core停止中に継続補正を登録する。起動は次回Core開始時だけで、このscriptは起動しない。
set -euo pipefail
[[ "$EUID" -eq 0 ]] || { echo 'sudoで実行してください' >&2; exit 1; }
discipline_workspace="${1:-/home/nvidia/patasmonkey_ws}"
# unit内のshell引用を壊す任意パスは受け付けない。
[[ "$discipline_workspace" =~ ^/[a-zA-Z0-9_./-]+$ ]] || exit 1
for unit in start-pm.service pm-mission-bag.service pm-debug-bag.service pm-vehicle-control.service pm-gnss-clock.service pm-gnss-discipline.service pm-gnss-chrony.service; do
    state="$(systemctl is-active "$unit" || true)"
    case "$state" in active|activating|deactivating)
        echo "$unit を正常停止してから登録してください" >&2; exit 1;;
    esac
done
command -v chronyd >/dev/null || { echo 'Core等を停止後、sudo apt-get install chrony を実行してください' >&2; exit 1; }
[[ -f /etc/systemd/system/pm-gnss-clock.service ]] || {
    echo '先にinstall_jetson_gnss_startup.shで起動時補正を登録してください' >&2; exit 1;
}
discipline_share="$discipline_workspace/install/pm_robot_manager/share/pm_robot_manager"
discipline_permissions="$discipline_workspace/src/pm_robot_manager/pm_robot_manager/gnss_discipline_permissions.py"
[[ -f "$discipline_share/config/chrony_gnss.conf" && -f "$discipline_share/config/gnss_discipline.yaml" &&
   -f "$discipline_workspace/install/pm_robot_manager/lib/pm_robot_manager/gnss_discipline" &&
   -f "$discipline_permissions" ]] || {
    echo 'pm_robot_managerをデプロイ・buildしてください' >&2; exit 1;
}
id nvidia >/dev/null
discipline_backup="/var/backups/pm-gnss-discipline/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$discipline_backup"
for item in /etc/pm-gnss-discipline.conf /etc/systemd/system/pm-gnss-{chrony,discipline}.service /etc/systemd/system/start-pm.service.d/pm-gnss-discipline.conf /usr/local/libexec/pm_gnss_discipline_permissions.py; do
    if [[ -e "$item" ]]; then cp -a --parents "$item" "$discipline_backup/"; fi
done
# chrony packageの自動起動・NTPとの二重補正を防ぐ。元の状態はbackupへ残す。
# chrony.conf全体は上書きしない。専用serviceには専用の設定だけを渡す。
for unit in chrony.service systemd-timesyncd.service ntp.service; do
    systemctl is-enabled "$unit" > "$discipline_backup/$unit.enabled" 2>/dev/null || true
    systemctl is-active "$unit" > "$discipline_backup/$unit.active" 2>/dev/null || true
    if systemctl cat "$unit" >/dev/null 2>&1; then systemctl disable --now "$unit"; fi
done
install -m 0644 "$discipline_share/config/chrony_gnss.conf" /etc/pm-gnss-discipline.conf
install -D -m 0644 "$discipline_permissions" /usr/local/libexec/pm_gnss_discipline_permissions.py
cat > /etc/systemd/system/pm-gnss-chrony.service <<'EOF'
[Unit]
Description=Patasmonkey GNSS slew-only clock discipline
Requires=pm-gnss-clock.service
After=pm-gnss-clock.service
Before=start-pm.service
PartOf=start-pm.service
StopWhenUnneeded=yes
[Service]
Type=simple
# directoryの所有者はUserで決まる。Exec間の再設定でrootへ戻らないよう明示する。
User=nvidia
Group=nvidia
UMask=0077
# !はUser/Groupによる降格だけをこのコマンドから外す。+と異なりcapability制限と
# sandboxは維持する。chrony 3.5はrootで開始し、自身の-uでnvidiaへ降格する。
ExecStart=!/usr/sbin/chronyd -n -u nvidia -f /etc/pm-gnss-discipline.conf
ExecStartPost=!/usr/bin/python3 -I /usr/local/libexec/pm_gnss_discipline_permissions.py grant-input
# root初期化時のnvidia所有0700への到達にDAC_OVERRIDE、socket変更にCHOWN/FOWNER。
# chronydは降格時に時計補正以外の権限を落とし、helperは起動後だけ短時間実行する。
CapabilityBoundingSet=CAP_SYS_TIME CAP_SETUID CAP_SETGID CAP_CHOWN CAP_FOWNER CAP_DAC_OVERRIDE
NoNewPrivileges=yes
RuntimeDirectory=pm-gnss-discipline
RuntimeDirectoryMode=0700
StateDirectory=pm-gnss-discipline
StateDirectoryMode=0700
TimeoutStartSec=15
ProtectSystem=strict
ProtectHome=yes
PrivateTmp=yes
Restart=on-failure
RestartSec=3
EOF
cat > /etc/systemd/system/pm-gnss-discipline.service <<EOF
[Unit]
Description=Patasmonkey live NAV-PVT to chrony bridge
BindsTo=start-pm.service
After=start-pm.service pm-gnss-chrony.service
PartOf=start-pm.service
[Service]
Type=simple
User=nvidia
Group=nvidia
Environment=HOME=/home/nvidia
Environment=ROS_DOMAIN_ID=0
Environment=FASTRTPS_DEFAULT_PROFILES_FILE=$discipline_workspace/install/pm_bringup/share/pm_bringup/config/dds_transport_2m.xml
ExecStart=/bin/bash -c 'source /opt/ros/foxy/setup.bash && source /home/nvidia/ros2_ws/install/setup.bash && source $discipline_workspace/install/setup.bash && exec ros2 run pm_robot_manager gnss_discipline --ros-args --params-file $discipline_share/config/gnss_discipline.yaml'
NoNewPrivileges=yes
CapabilityBoundingSet=
KillSignal=SIGINT
Restart=on-failure
RestartSec=3
EOF
mkdir -p /etc/systemd/system/start-pm.service.d
cat > /etc/systemd/system/start-pm.service.d/pm-gnss-discipline.conf <<'EOF'
[Unit]
# 補正機能の故障でCore/手動運用自体を停止させない。
Wants=pm-gnss-chrony.service pm-gnss-discipline.service
After=pm-gnss-chrony.service
EOF
systemctl daemon-reload
systemd-analyze verify /etc/systemd/system/pm-gnss-{chrony,discipline}.service /etc/systemd/system/start-pm.service
echo "継続補正を登録しました。Core等は起動していません。バックアップ: $discipline_backup"
