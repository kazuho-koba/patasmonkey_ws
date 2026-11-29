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
    # 合成publisherはroot、bridgeは一般ユーザー。異UID間のFast DDS SHM制約を
    # socket権限の試験と混同しないよう、この試験のROS通信はUDPだけに限定する。
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(
        Path(__file__).resolve().parents[1]/'config/control_dds_udp.xml')
    import rclpy
    from std_msgs.msg import String
    from ublox_msgs.msg import NavPVT
    from pm_robot_manager.gnss_discipline_permissions import prepare, grant_input

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--chronyd', required=True)
    parser.add_argument('--chronyc', required=True)
    parser.add_argument('--chrony-user', default='developer', help='chronyd起動後の非特権ユーザー')
    parser.add_argument('--reproduce-old-permissions', action='store_true',
                        help='修正前のroot所有directory/socketで送信拒否を再現する')
    parser.add_argument('--reproduce-exec-owner-reset', action='store_true',
                        help='ExecStartPre後にsystemdがroot所有へ戻す旧unit条件を再現する')
    args = parser.parse_args()
    directory = Path(tempfile.mkdtemp(prefix='pm-clock-smoke-'))
    # Ubuntuのchrony 3.5は-xでも起動時root確認がある。起動後は指定ユーザーへ降格する。
    account = pwd.getpwnam(args.chrony_user)
    if args.reproduce_old_permissions:
        os.chown(str(directory), 0, account.pw_gid)
        directory.chmod(0o770)
    else:
        prepare(directory, directory, account.pw_uid, account.pw_gid)
    source = Path(__file__).resolve().parents[1]/'config/chrony_gnss.conf'
    config = source.read_text().replace('/run/pm-gnss-discipline', str(directory)).replace(
        '/var/lib/pm-gnss-discipline', str(directory))
    (directory/'chrony.conf').write_text(config)
    (directory/'bridge.yaml').write_text(
        'gnss_discipline:\n  ros__parameters:\n    socket_path: '+str(directory/'navpvt.sock')+'\n')
    daemon = bridge = node = None
    states = []
    # 本番のbounding setからSYS_TIMEだけを外す（-xで時計制御しない試験のため）。
    # rootでも無制限の権限で試験せず、0700 directory到達に必要なDAC_OVERRIDEも検証する。
    restricted = [sys.executable, str(Path(__file__).resolve().with_name('limited_clock_test_exec.py'))]
    rclpy.init()
    try:
        with (directory/'chrony.log').open('w') as daemon_log, (directory/'bridge.log').open('w') as bridge_log:
            if args.reproduce_exec_owner_reset:
                # 旧unitはUser未指定。prepare成功後も次のExecでsystemdがUID=0へ戻す。
                prepare(directory, directory, 0, account.pw_gid)
            daemon = subprocess.Popen(restricted+[args.chronyd, '-x', '-d', '-u', args.chrony_user,
                                      '-f', str(directory/'chrony.conf')],
                                      stdout=daemon_log, stderr=subprocess.STDOUT)
            deadline = time.monotonic()+5
            while not (directory/'navpvt.sock').exists() and time.monotonic() < deadline:
                if daemon.poll() is not None:
                    raise RuntimeError('chronyd起動失敗: '+(directory/'chrony.log').read_text())
                time.sleep(.05)
            if args.reproduce_exec_owner_reset:
                prepare(directory, directory, 0, account.pw_gid)
                try:
                    grant_input(directory, account.pw_uid, account.pw_gid)
                except RuntimeError as exc:
                    assert '所有者/mode' in str(exc), str(exc)
                    print(json.dumps({'result': 'OWNER_RESET_REPRODUCED',
                                      'artifact_directory': str(directory),
                                      'runtime_uid': directory.stat().st_uid,
                                      'error': str(exc), 'chrony_clock_control': False}, indent=2))
                    return
                raise AssertionError('root所有への再設定を検出できませんでした')
            if not args.reproduce_old_permissions:
                # 修正unitのUserは降格先と同じ。各Exec前にdirectoryを再準備しても所有者を維持。
                prepare(directory, directory, account.pw_uid, account.pw_gid)
                subprocess.run(restricted+[sys.executable, '-c',
                    'import sys; from pathlib import Path; '
                    'from pm_robot_manager.gnss_discipline_permissions import grant_input; '
                    'grant_input(Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]))',
                    str(directory), str(account.pw_uid), str(account.pw_gid)], check=True)
            # 実機の同一boot proofを必要としない合成試験だけの起動入口。
            # 実機同様にbridgeは非特権。root実行ではsocket書込権限の欠陥を検出できない。
            bridge_environment = dict(os.environ, HOME=str(directory))
            bridge = subprocess.Popen(['setpriv', '--reuid='+str(account.pw_uid),
                '--regid='+str(account.pw_gid), '--clear-groups', sys.executable, '-c',
                'from pm_robot_manager import gnss_discipline as g; '
                'g.bootstrap_exists=lambda: True; g.main()', '--ros-args', '--params-file',
                str(directory/'bridge.yaml')], env=bridge_environment,
                stdout=bridge_log, stderr=subprocess.STDOUT)
            node = rclpy.create_node('gnss_discipline_smoke')
            publisher = node.create_publisher(NavPVT, '/navpvt', 1)
            subscription = node.create_subscription(String, '/pm/clock/discipline',
                                                      lambda msg: states.append(json.loads(msg.data)), 10)
            # 受信だけでなくsource選択に必要な複数の16秒窓を観測する。
            # 2窓ではchronyが統計不足（#?）のままなので、約70秒確保する。
            duration = 8 if args.reproduce_old_permissions else 70
            deadline, next_sample = time.monotonic()+duration, 0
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
                                    capture_output=True, text=True, timeout=5)
            (directory/'sources.txt').write_text(result.stdout)
            (directory/'status.json').write_text(json.dumps(states, indent=2))
            if args.reproduce_old_permissions:
                assert result.returncode != 0, result.stdout
                assert states and all(s['samples_sent'] == 0 for s in states), states
                assert any(s['state'] == 'chrony_unavailable' and
                           'Permission denied' in (s.get('socket_error') or '') for s in states)
                print(json.dumps({'result': 'REPRODUCED', 'artifact_directory': str(directory),
                                  'bridge_uid': account.pw_uid, 'samples_sent': 0,
                                  'chrony_clock_control': False}, indent=2))
                return
            result.check_returncode()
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
                              'bridge_uid': account.pw_uid,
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
