# pm_robot_manager

Jetson上でRobot Coreとbag recorderのsystemd unitを操作し、ROS 2 service/topicでGUIへ状態を返すpackageです。ManagerはCoreから独立して常駐し、GUI終了やROS client切断だけではCore・bagを停止しません。

## 管理対象

- `start-pm.service` は `pm_bringup pm_core.launch.py` を起動します。
- `pm-mission-bag.service` は `pm_bringup mission_bag.launch.py` を起動します。boot targetからCoreの後に開始し、GUIからのCore起動には連動しません。Core停止時は先にbagの終了処理を行います。
- `pm-debug-bag.service` は `pm_bringup debug_bag.launch.py` を起動します。Core稼働中にGUIから個別に開始できます。
- `pm-vehicle-control.service` は `pm_bringup pm_drive.launch.py` を起動します。boot時のローカル操縦とGUIの走行許可で共用します。
- `pm-robot-manager.service` は常駐し、上記3 unitの状態と操作serviceを提供します。

Core停止serviceは、Debug、Missionの順でrecording stop serviceを呼びます。各recorderがrosbag processへSIGINTを送り、`metadata.yaml`の存在、`ros2 bag info`の終了コード、`completion.json`の`verified`を確認した後にunitが終了します。Managerはbag unitのinactive状態とcompletion fileの検証を待ってからCoreを停止します。検証が失敗したりrecorder応答が失われた場合は、bagへの強制signalを送らずCore停止を中断します。

systemdからbag unitを直接停止する場合も、各unitの`ExecStop`が`stop_bag_wait`を実行します。recorderはJetson上の状態fileに出力先とsystemd invocation IDを記録し、helperは同じIDの`completion.json`だけを採用します。helperは`metadata.yaml`、`ros2 bag info`、completionの検証後に戻ります。検証が失敗した場合もunitを先へ進めず待機するため、管理者が状態を確認するまでCore停止も保留されます。bag unitでは`TimeoutStopSec=infinity`、`SendSIGKILL=no`を指定し、保存確認前のsystemd強制終了を無効にしています。

## ROS interface

| 操作・状態 | Interface |
|---|---|
| Core start / stop / status | `/pm/robot_manager/start`, `/pm/robot_manager/stop`, `/pm/robot_manager/get_status` |
| Mission bag start / stop | `/pm/robot_manager/mission_bag/start`, `/pm/robot_manager/mission_bag/stop` |
| Debug bag start / stop | `/pm/robot_manager/debug_bag/start`, `/pm/robot_manager/debug_bag/stop` |
| recorder内部のgraceful stop | `/pm/robot_manager/{mission,debug}_bag/request_stop` |
| recorder詳細状態 | `/pm/robot_manager/{mission,debug}_bag/status` |
| Manager heartbeatと全状態 | `/pm/robot_manager/status` |

bag recorderの内部stop serviceはrecord_trial processが提供します。外部GUIはManagerのbag stop serviceを呼び、Managerが保存完了まで待ちます。

## Jetsonへの配置

packageをFoxy workspaceへinstallした後、systemd templateとsudoers fragmentを配置します。unitの配置後は`visudo`でsudoers構文を確認してからdaemonをreloadしてください。

```bash
source /opt/ros/foxy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/patasmonkey_ws/install/setup.bash
SYSTEMD_SHARE="$(ros2 pkg prefix pm_robot_manager)/share/pm_robot_manager/systemd"
sudo install -m 0644 "$SYSTEMD_SHARE/start-pm.service" /etc/systemd/system/
sudo install -m 0644 "$SYSTEMD_SHARE/pm-mission-bag.service" /etc/systemd/system/
sudo install -m 0644 "$SYSTEMD_SHARE/pm-debug-bag.service" /etc/systemd/system/
sudo install -m 0644 "$SYSTEMD_SHARE/pm-robot-manager.service" /etc/systemd/system/
sudo install -m 0644 "$SYSTEMD_SHARE/pm-vehicle-control.service" /etc/systemd/system/
sudo install -m 0440 "$SYSTEMD_SHARE/pm-robot-manager.sudoers" /etc/sudoers.d/pm-robot-manager
sudo visudo -cf /etc/sudoers.d/pm-robot-manager
sudo systemctl daemon-reload
sudo systemctl enable start-pm.service pm-robot-manager.service pm-mission-bag.service pm-vehicle-control.service
```

boot時はmulti-user.targetからManager、Core、Mission bag、走行制御を開始します。Mission bagと走行制御にはAfter=start-pm.serviceを指定してCoreの後に起動します。GUIからCoreだけを開始してもMission bagと走行制御はOFFのままです。Mission/Debugと走行制御は各ボタンで独立して開始します。GUIを閉じても管理対象のlaunchは継続します。Core unitはSIGINTで正常停止し、wrapperのsignal由来の終了コード130/143をSuccessExitStatusとして扱うため、正常停止をfailedと表示しません。

初回配置やunit更新はJetson上で別途実施します。このrepository内のunit template変更だけでは稼働中Jetsonへ反映されません。

### GUI開始の取消と遅延起動防止

GUIからのCore STARTは`startup_timeout_sec`（既定60秒）以内にactiveを確認する。
GNSS依存待ちでinactiveのままでもsystemdのstart jobがあればSTARTINGと表示する。
GUIのCANCEL START、開始失敗、タイムアウト時は、Core・走行・Mission/Debugの
所有unitへ一括の`stop --no-block`を送り、開始予約の消失とunit停止を確認する。
既存bagが稼働中ならExecStopの正常保存を待ち、強制終了はしない。
取消の停止確認は`shutdown_timeout_sec`を使い、確認不能なら再STARTを拒否して
STOPの再実行を要求する。正常取消ではUGVの開始予約を残さず、GNSS時刻取得自体は続く場合がある。

加えてCore・走行・Mission/DebugのExecConditionが、同じbootの起動許可tokenを確認する。
GUIの開始許可は期限付きで、取消時はsystemd stop送信より先に失効させる。
Coreのactiveを確認した後だけ、独立bag/走行開始用の継続許可へ切り替える。
これにより、取消命令が通信・権限エラーになった場合や、Managerが待機中に終了した場合も、
取消済み・期限切れの要求で後からCoreを起動しない。

tokenは`~/.ros/pm_robot_manager/core_start_authorization.json`へatomicに保存する。
破損は起動拒否とし、手動削除で復帰させずGUIのSTOP確認→明示STARTを使う。
boot IDが変われば過去のGUI取消は引き継がず、次回bootの既定自動起動は維持する。
新しいGUI START、または`/pm/robot_manager/start`による明示STARTが必要であり、
取消後に単に`systemctl start`だけを実行しても同じbootの許可は復活しない。

**この保護にはコードのbuildだけでなく、unitとsudoersの再登録が必要。**
Jetson側でCore・bag・走行を正常停止してから
`sudo bash scripts/install_robot_manager_systemd.sh`を実行する。
既存のGNSS drop-inは保持するので、GNSS登録済みならその再登録は不要。
GUI側もpm_guiを反映する。今回の検証は開発PCの模擬systemdであり、実機の停止/起動試験は未実施。

### GNSS時刻・初期化・記録安定化を待つ起動（推奨構成）

今回の実機起動はRTC方式ではなくGNSSを時刻源にする。通常デプロイ後に以下を実行する。
Core・Mission/Debug bag・走行制御は事前に正常停止する。登録ではUGVを起動しない。

```bash
# Jetsonホスト。前提: pm_config、pm_control、pm_robot_manager、pm_recording、pm_bringupを反映・build済み。
# Core・bag・走行が停止済みであることを確認してから、時刻serviceも停止する。
sudo systemctl stop pm-gnss-clock.service
sudo apt-get install python3-serial python3-yaml
sudo bash ~/patasmonkey_ws/scripts/install_jetson_gnss_startup.sh
```

起動順はGNSS UTC取得→Core/センサ/VO/記録/ODrive接続→方位・VO初期化と
記録安定化→新しい中立指令確認→駆動許可。方位初期化は車輪静止を使うので、
ODriveの接続・エンコーダ取得は先に行うが、初期化待ち中はIDLEを維持する。

- GNSS bootstrapは`pm_config/config/ublox_f9p.yaml`のdeviceとuart1.baudrateを読む。
  Coreより前にUARTを一時所有し、UBX NAV-PVTの日時有効flag・UTC確定・精度100 ms以内を
  確認する。異なる3 epochが単調時計と整合して進んだ後、OSへUTCを設定してポートを閉じる。
  RTK FIXは日時判定の条件ではない。衛星からUTCが確定するまで待機する。
- システム時計とROS stampはUTC/Unix時刻。表示だけ`Asia/Tokyo`（JST）にする。
  秒数に9時間を加算しない。PPS同期ではなく、UART転送等の遅延が残る。
- 未設定RTCによる上書きと、起動後のNTPによる時刻stepを避けるため、登録時に
  NVIDIAのboot RTC復元を無効化し、systemd-timesyncdを停止・disableする。
  GNSS確認が済む前にCoreは始まらず、衛星が受からなければ操縦も開始しない。
- bagのExecStartPreは同じbootのGNSS設定証拠と時刻整合を確認するとNTP待ちを省略する。
- VOは既存のjerk待ちを維持する。車体を静止させ方位初期化がREADYになるのを待ち、
  短いjerkを加える。VOの初期化成功を偽装したり、動かして初期化するために
  モーターを先に許可したりはしない。jerkがなければ待機が続く。
- `/pm/startup/status`（String JSON）に待機理由、`/pm/startup/ready`（Bool）に許可を1 Hz通知。
  方位READY、OpenVINS healthがinitialized/running、新鮮なVO/local odometryが必要。
- `config/startup_readiness.yaml`で記録安定化5秒、書込み停滞上限3秒、状態鮮度3秒、
  odometry鮮度1秒、必須記録topicを設定できる。標準設定では画像4系統、OAK IMU、WIT IMU、
  camera_info、wheel odometry、motor_state、VO/local odometry、navpvt、fix、TFの
  writer件数が全て増えていることも必要。
- writerの1 Hz `writer_progress.yaml`と実bagサイズを確認し、起動ID変更・記録停止・
  必須topic停止・書込み停滞では安定期間をリセットして許可を取り消す。
  fsync/電源断耐性や個々の画像内容の正しさを保証するものではない。最終保存検証は従来どおり。
- 準備完了後、スティック中立のままenableボタンを押して新しい中立指令を送る。
  その後に操縦する。準備完了だけで保持済みのスティック入力を再生しない。
  bag停止や初期化状態喪失では走行出力をゼロ/IDLEへ戻す。再許可後も新しい中立が必要。
  GUIのCoreだけの再開にbag/走行unitは自動連動しないため、それぞれ開始する。

変更は開発PC側のソース。実機反映・電源投入・衛星取得・jerk・非駆動受入試験は別途必要。
GNSS未接続・モーター給電OFFでは条件を満たせないことが正常動作となる。
GNSS時刻serviceは`User=nvidia`と補助group`dialout`で動かし、必要な
`CAP_SYS_TIME`だけを`AmbientCapabilities`/`CapabilityBoundingSet`で付与する。
ユーザー全体やPython実行ファイルへの権限付与はしない。helperはroot所有で配置し、
`/usr/bin/python3 -I`で個人領域のmodule/PYTHONPATHを除外して実行する。
`python3-serial`と`python3-yaml`はsystem環境に必要。OS側に導入済みなら再導入は不要。
登録時に同じ条件で依存を検査し、不足時は設定変更前に停止する。
設定済み証拠はsystemdがnvidia所有・0700で用意する`/run/pm-gnss-clock/utc.json`へ
atomic保存する。一般filesystemは`ProtectSystem=strict`、homeはread-onlyとし、
サービスの書込み先をこのruntime directoryに限定する。
この変更の反映にはpm_robot_managerのbuildとGNSS登録スクリプトの再実行が必要。
登録前設定とNTP状態は`/var/backups/pm-gnss-startup/`へ保存する。
時刻源をGNSSから戻す場合は、Core/記録を止めてdrop-inを復元してからNTP等を再設定する。
稼働中のROS時計をstepさせない。

### 旧RTC/NTP方式（GNSS起動と併用しない）

旧RTC方式を明示選択するJetsonでは、通常のunit登録に加えて
`sudo bash scripts/install_jetson_clock.sh`を実行する。これはUGVを起動しない。
既存のCore・bag・走行制御を正常停止した状態で登録する。

- NVIDIAのRTC復元をdrop-inで検証付きに置換する。未設定（2020年未満）や
  最後の保存時刻より古いバックアップRTCからsystem時計を巻き戻さない。
- NTP同期済み時刻だけをバックアップRTCへ初回・60秒ごと・shutdown時に保存する。
  RTC番号は固定せずdriver名から識別し、UTCとして扱う。
- CoreとMission bagは`pm-clock-ready.service`を待つ。NTP同期済み、または
  妥当なバックアップRTCとsystem時計が一致した場合に起動する。
  90秒以内に確認できなければ起動を失敗させ、古い保存時刻を実時刻と見なさない。
- 完全な電源断後にもRTCが進むことがオフライン起動の前提。保持しない場合は
  バックアップ電源の点検が必要で、ソフトウェアだけでは電源OFF期間を補えない。
  年や保存時刻との比較は妥当性検査であり、RTCの精度を保証する校正ではない。

登録後は、まず非駆動の条件でboot・電源断後のRTC保持を検証する。
RTCもNTPも使えない場合は、回線を復旧してから
`sudo systemctl restart pm-clock-ready.service`で時刻準備を再確認する。
Core・bag・走行制御の再開はそれぞれ明示操作が必要であり、準備確認だけでは再開しない。
drop-inとhelperの元の状態は`/var/backups/pm-rtc-clock/`へ保存する。

Mission/Debug unitは`systemd-timesyncd.service`による保存時計の復元後に、
`wait_bag_clock`をExecStartPreで実行します。NTP同期を最大45秒待ち、未同期でも
2020年以降なら復元時計を使用して警告を記録します。2000年など未復元の時計では
録画開始を失敗させます。CoreとManagerはこの待機に依存しません。
`PM_BAG_CLOCK_WAIT_SEC`と`PM_BAG_CLOCK_MIN_YEAR`はunitの環境変数で変更できます。
ネットなしで復元時計そのものが不正な場合、正しい日付は保証できません。
自動bag名はlaunch定義作成時ではなく録画開始段階で生成します。
既存の誤った名前やbag内timestampは変更しません。

ExecStartPreでもROS overlayをsourceしてからconsole scriptを実行します。
boot後に時刻確認処理のpackage解決エラーが出た場合、CoreとManagerを停止せず
`sudo bash ~/patasmonkey_ws/scripts/update_bag_clock_systemd.sh`でbag unitだけ
更新してMission記録を復旧できます。Mission/Debug録画が停止中であることが前提です。

### GUI停止時の保存先未作成bag

Mission/Debug停止時、Managerはrecorderのoutputとsystemd起動IDを照合します。
保存先不在ならunitのprocessをSIGSTOPで一時停止して再確認し、SIGKILLで
対象bag unitだけを取消します。保存先が存在する場合は従来どおり保存検証を待ちます。
保存先不明、起動ID不一致、権限・状態取得エラーでは強制停止しません。
取消は保存成功ではなくCANCELLEDとして扱い、GUI状態はSTOPPEDへ戻します。
この機能には更新したManagerとsudoersのJetson側配置が必要です。

## GUIからの走行許可（モーターイネーブル）

Core、bag、走行許可は別々に操作する。`pm_core.launch.py`は既定で
`use_teleop:=false use_vehicle_interface:=false`となり、joy入力nodeだけを残す。
systemd登録後はbootでCore・Mission bag・モーター制御を起動する。
F710のUSB受信機をJetsonに挿しておけば、ネットやノートPC、GUIなしで操縦できる。
CoreとManagerは`network-online.target`を待たずに起動する。
従来の単体teleop/vehicle launchと旧一括launchの既定動作は維持する。

走行許可には独立した`pm-vehicle-control.service`を使う。このunitは
`pm_bringup/pm_drive.launch.py`から速度指令変換とvehicle interfaceを起動し、
既存の`/pm/joy`入力を再利用する。`Install`節によりbootでenableできる。
Coreへの`BindsTo`依存により、Core終了時は走行用unitも停止する。
`Restart=no`により、走行用nodeの異常終了後に自動で再許可しない。

- START: `/pm/robot_manager/vehicle/start` (`std_srvs/srv/Trigger`)
- STOP: `/pm/robot_manager/vehicle/stop` (`std_srvs/srv/Trigger`)
- 接続・出力許可状態: `/pm/vehicle/status` (`std_msgs/msg/String`、JSON)
- Managerの既存status JSONに`vehicle`項目を追加する。
  `state`は走行用launchの状態であり、車両が実際に動いていることを意味しない。
  `detail.connected`はODrive接続、`detail.armed`は中立指令確認後の出力許可、
  `detail.emergency_stop`は緊急停止ラッチを示す。`fresh`は3秒以内の受信を示す。

STARTはCore稼働中だけ受け付け、旧Coreや手動launchの同名走行nodeとの重複を拒否する。
systemdのactiveだけで接続成功と判断せず、新しいODrive接続statusを待つ。
接続待受timeoutでは走行用unitを停止し、遅れて有効になるprocessを残さない。

停止時はsystemdのinactiveに加えて、ROS graphから走行nodeが消えるまで
STOPPINGを維持する（最大`shutdown_timeout_sec`）。異常終了後はDDSに古い
node情報が残ることがあるため、次のSTARTも最大`startup_timeout_sec`まで
消失を待つ。期限内に消えないnodeは重複起動の原因として拒否し、手動launchを
勝手に停止しない。failed状態の管理unitは停止処理をやり直してから確認する。
systemd状態照会のprocess起動失敗・timeoutは最大3回再試行し、開始/停止命令は
自動再発行しない。開始失敗と停止確認失敗は両方をエラーに残す。

ODriveはIDLEでゼロ速度を設定し、接続後に届いた新しい生`/cmd_vel_joy`のゼロ指令を
確認するまでclosed-loopを要求しない。車両制約による変換後のゼロは中立判定に使わない。
USB再接続時にも同じ確認を要求する。停止時は各軸へゼロ速度とIDLEを要求してから終了する。
緊急停止はnode再起動まで保持し、USB再接続で解除しない。
これは非常停止装置や物理的なモーター停止確認を代替するものではない。

GUIの走行STOPはbag操作とは別workerで処理し、bagの保存待ちで受付を遅らせない。
Core STOPは走行用launch、bagの正常保存、Coreの順で停止する。
GUI終了や通信断だけでは走行許可を解除しないため、GUIなしでもjoystick操作を継続できる。

### 後日Jetsonへ反映する際

`pm_control`、`pm_teleop`、`pm_bringup`、`pm_robot_manager`を反映・ビルドする。
Coreとbagと走行用unitを正常停止した後、従来の
`sudo bash scripts/install_robot_manager_systemd.sh`で新unit、Core unit、sudoersを更新する。
このスクリプトはManagerだけを再起動し、Core・Mission bag・走行用unitを
次回boot用にenableする。走行用unitをその場で起動する処理はない。
旧unit/drop-inが独自の起動設定を持つ場合は、重複する走行nodeがないことを確認する。
GUI側は`pm_gui`を反映する。開発PCのmockでは実機やsystemdを操作しない。

### ネットワークなしでの起動・操縦・記録

1. F710のUSB受信機をJetsonへ接続し、スティックを中立にして電源を入れる。
2. GNSS方式ではUTC確定後にCore・Mission bag・走行制御が開始する。初期化と記録安定化、
   ODrive接続後の新しい中立指令を確認するまで出力を許可しない。GUIのSTART操作は不要。
3. 通常操縦は既存のenableボタン（番号4）を押してスティックを操作する。
   Turboボタン（番号1）も既存設定どおり有効。物理配置はF710のモード設定に依存する。
4. ゲームパッド指令が0.3秒以上途絶えた場合は既存処理で停止する。
   自律走行は明示的な開始が必要で、bootだけでは開始しない。
5. 記録はMission bagの保存先へ継続する。NTP未同期でも時計の年が2020以上なら
   最大45秒の待機後に復元済み時計で開始する。待機中のデータは記録されず、
   UTC精度も保証されない。ディスク容量・センサ故障で記録できない場合はある。
6. 電源断前はJetsonを通常のOS shutdownで終了し、bagの保存完了を待つ。
   電源を直接切ることは正常終了の代わりにならない。

`Restart=no`とCoreへの`BindsTo`は維持する。走行node異常終了やCore停止後は
自動で再許可せず、GUIのSTARTまたはローカルのサービス開始で復帰する。
次回bootの自動走行制御を無効化する場合は
`sudo systemctl disable pm-vehicle-control.service`（現在の稼働は停止しない）。

## 接続status待受timeoutと制御DDS経路

`pm_robot_manager`と`pm_drive.launch.py`は、既定で本packageの
`config/control_dds_udp.xml`を使い、Fast DDSのUDPv4経路で管理/制御messageを交換する。
SHM経路が不調でも、同じホスト上のODrive接続statusを確認できるようにするための設定。
ROS_DOMAIN_ID、topic/service、QoS、画像/bagのDDS設定は変更しない。
Managerは`rclpy.init()`前、走行launchは子node起動前に設定する。
専用設定の明示指定には`PM_ROBOT_MANAGER_DDS_PROFILE`環境変数と
`drive_dds_profile`launch引数を使う。

ODriveが接続済みでもstatusが届かなければSTARTはtimeoutし、走行unitを停止する。
接続確認を省略したり、timeoutだけを無制限に延長したりはしない。
修正コードのビルド/sourceだけでは稼働中のManagerは更新されないため、
Managerだけを`sudo systemctl restart pm-robot-manager.service`で再起動する。
走行unitは自動起動せず、次の明示STARTで新しいDDS設定を使う。
