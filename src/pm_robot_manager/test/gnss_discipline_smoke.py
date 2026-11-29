"""合成NAV-PVT→ROS bridge→実chronyを非駆動で検証する手動smoke test。

chronydには必ず-xを付け、OS時計を変更させない。専用ROS domainを使い実センサは
起動しない。起動時proofの検査だけを子プロセス内で置換し、本番の検査は変更しない。
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import pwd
import subprocess
import sys
import tempfile
import time


def main():
    import rclpy
    from std_msgs.msg import String
    from ublox_msgs.msg import NavPVT

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--chronyd', required=True)
    parser.add_argument('--chronyc', required=True)
    parser.add_argument('--chrony-user', default='developer', help='chronyd起動後の非特権ユーザー')
    args = parser.parse_args()
    directory = Path(tempfile.mkdtemp(prefix='pm-clock-smoke-'))
    # Ubuntuのchrony 3.5は-xでも起動時root確認がある。起動後は指定ユーザーへ降格する。
    account = pwd.getpwnam(args.chrony_user)
    os.chown(str(directory), account.pw_uid, account.pw_gid)
    source = Path(__file__).resolve().parents[1]/'config/chrony_gnss.conf'
    config = source.read_text().replace('/run/pm-gnss-discipline', str(directory)).replace(
        '/var/lib/pm-gnss-discipline', str(directory))
    (directory/'chrony.conf').write_text(config)
    (directory/'bridge.yaml').write_text(
        'gnss_discipline:\n  ros__parameters:\n    socket_path: '+str(directory/'navpvt.sock')+'\n')
    daemon = bridge = node = None
    states = []
    rclpy.init()
    try:
        with (directory/'chrony.log').open('w') as daemon_log, (directory/'bridge.log').open('w') as bridge_log:
            daemon = subprocess.Popen([args.chronyd, '-x', '-n', '-u', args.chrony_user,
                                      '-f', str(directory/'chrony.conf')],
                                      stdout=daemon_log, stderr=subprocess.STDOUT)
            deadline = time.monotonic()+5
            while not (directory/'navpvt.sock').exists() and time.monotonic() < deadline:
                if daemon.poll() is not None:
                    raise RuntimeError('chronyd起動失敗: '+(directory/'chrony.log').read_text())
                time.sleep(.05)
            # 実機の同一boot proofを必要としない合成試験だけの起動入口。
            bridge = subprocess.Popen([sys.executable, '-c',
                'from pm_robot_manager import gnss_discipline as g; '
                'g.bootstrap_exists=lambda: True; g.main()', '--ros-args', '--params-file',
                str(directory/'bridge.yaml')], stdout=bridge_log, stderr=subprocess.STDOUT)
            node = rclpy.create_node('gnss_discipline_smoke')
            publisher = node.create_publisher(NavPVT, '/navpvt', 1)
            subscription = node.create_subscription(String, '/pm/clock/discipline',
                                                      lambda msg: states.append(json.loads(msg.data)), 10)
            # 受信だけでなくsource選択に必要な複数の16秒窓を観測する。
            # 2窓ではchronyが統計不足（#?）のままなので、約70秒確保する。
            deadline, next_sample = time.monotonic()+70, 0
            while time.monotonic() < deadline:
                if bridge.poll() is not None or daemon.poll() is not None:
                    raise RuntimeError('bridgeまたはchronydが途中終了しました')
                now = time.monotonic()
                if now >= next_sample:
                    next_sample = now+1
                    stamp = time.time()
                    dt = datetime.fromtimestamp(stamp, timezone.utc)
                    msg = NavPVT()
                    msg.year, msg.month, msg.day = dt.year, dt.month, dt.day
                    msg.hour, msg.min, msg.sec = dt.hour, dt.minute, dt.second
                    msg.nano = dt.microsecond*1000
                    msg.valid, msg.flags2, msg.t_acc = 7, 224, 1000000
                    publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=.05)
            result = subprocess.run([args.chronyc, '-h', str(directory/'chronyd.sock'), 'sources'],
                                    capture_output=True, text=True, check=True, timeout=5)
            (directory/'sources.txt').write_text(result.stdout)
            assert any(s['samples_sent'] >= 20 for s in states), states
            # 選択済み（#*）を要求し、単なるsocket送信成功と区別する。
            assert '#* GNSS' in result.stdout, result.stdout
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            assert states[-1]['state'] == 'gnss_stale', states[-1]
            (directory/'status.json').write_text(json.dumps(states, indent=2))
            print(json.dumps({'result': 'PASS', 'artifact_directory': str(directory),
                              'samples_sent': states[-1]['samples_sent'],
                              'chrony_clock_control': False}, indent=2))
    finally:
        # 自分で起動した2プロセスだけを正常停止し、終了まで待つ。
        for process in (bridge, daemon):
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
