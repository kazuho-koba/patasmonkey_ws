"""起動時刻の確度に合わせてローカル手動運用を選ぶ。稼働中の時計は変更しない。"""
from datetime import datetime
from pathlib import Path
import uuid

import yaml
from pm_robot_manager.gnss_clock import clock_status, manual_without_gnss


def automatic_trial_name():
    """未同期起動が同じ近似日時へ戻っても、以前のbag/付帯ログへ上書きしない。"""
    name = 'rosbag2_'+datetime.now().strftime('%Y_%m_%d-%H_%M_%S')
    if clock_status().get('source') == 'unsynchronized_estimate':
        name += '_unsynced_'+uuid.uuid4().hex
    return name


def configure_manual_fallback(context, receiver_config):
    """GNSSが使えないbootでは既存use_gnss=false経路へ切替える。架空fixは作らない。

    後からGNSSを受信しても、この走行中にmap frameや時計を切り替えない。
    受信機が存在すればraw GNSSの観測だけ継続し、後からの検証に利用できる。
    """
    status = clock_status()
    fallback = manual_without_gnss(status)
    if fallback:
        context.launch_configurations['use_gnss'] = 'false'
        context.launch_configurations['use_execution_manager'] = 'false'
        device = yaml.safe_load(Path(receiver_config).read_text())['ublox_gps_node']['ros__parameters']['device']
        context.launch_configurations['_monitor_gnss_receiver'] = 'true' if Path(device).exists() else 'false'
    context.launch_configurations['_manual_without_gnss'] = 'true' if fallback else 'false'
    return status
