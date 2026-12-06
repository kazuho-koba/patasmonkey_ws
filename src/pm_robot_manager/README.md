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

起動時刻を設定してから、Core・センサ・VO・記録・ODrive接続を開始する。
手動操縦では必須データの記録が安定した後、新しい中立指令を受けて駆動を許可する。
自律走行の準備には、方位初期化とローカルオドメトリを確認する。

- GNSS bootstrapは`pm_config/config/ublox_f9p.yaml`のdeviceとuart1.baudrateを読む。
  Coreより前にUARTを一時所有し、UBX NAV-PVTの日時有効flag・UTC確定・精度100 ms以内を
  確認する。異なる3 epochが単調時計と整合して進んだ後、OSへUTCを設定してポートを閉じる。
  日付の有効フラグは必須だが、独立した日付確認フラグは必須にしない。
  RTK FIXは日時判定の条件ではない。待機方針は`config/gnss_startup.yaml`で指定する。
  既定は`gnss_timeout_sec: 15.0`、`allow_without_gnss: true`。
  GNSS必須なら後者をfalseにする。待機秒数0は無期限となる。
- システム時計とROS stampはUTC/Unix時刻。表示だけ`Asia/Tokyo`（JST）にする。
  秒数に9時間を加算しない。PPS同期ではなく、UART転送等の遅延が残る。
- 未設定RTCによる上書きと、起動後のNTPによる時刻stepを避けるため、登録時に
  NVIDIAのboot RTC復元を無効化し、systemd-timesyncdを停止・disableする。
  Core起動前にGNSSとNTPの取得を並行して開始する。GNSSが確認できればその時点で採用し、
  確認できなければ15秒の期限で、取得済みのNTP時刻を使う。NTPの応答を追加で待つことはない。
  2台以上の異なるサーバーから得た時刻の差が1秒以内なら`source=NTP`として時計を合わせる。
  UDP/123とDNSが必要で、応答の一致は認証の代わりにはならない。
  NTPも使えなければ、システム時計または保存ファイルの更新時刻から近似時刻を選び、
  `source=unsynchronized_estimate`、`gnss_synchronized=false`を明記してCoreへ進む。
  電源OFF期間は分からないため、絶対日時の正しさは保証しない。UTCに9時間は加えず、
  JST表示だけを維持する。依存package/設定不備や時計変更権限の失敗は正常扱いしない。
- bagのExecStartPreは同じbootのGNSSまたはNTPによる設定記録と時刻の整合を確認すると、追加の同期待ちを省略する。
  明示的な未同期起動でも警告して記録へ進むが、GNSS同期成功とは表示しない。
- GNSS位置が使えないbootではCoreの既存`use_gnss=false`経路を選ぶ。磁気方位とlocal EKFの
  初期化を待ち、VO整列もそのREADY後に行う。GNSS位置を使う実行管理/経路計画は起動せず、
  ローカル手動操縦だけを対象とする。UTCだけ有効で位置未確定の場合もこの運用を選ぶ。
  受信機のdeviceが存在すればraw GNSS記録は継続するが、位置融合や時計更新は再開しない。
- `/pm/startup/ready`（Bool）は手動操縦の準備を1 Hzで通知する。画像4系統、OAK IMU、
  WIT IMU、CameraInfo、車輪オドメトリ、モーター状態、GNSSの書き込みと、
  実ファイルの継続増加を確認する。GNSSなしで起動した場合は `/fix` と `/navpvt` を除外する。
  `config/startup_readiness.yaml` の既定では記録安定化は5秒、書き込み停滞の上限は3秒。
- `/pm/startup/autonomy_ready`（Bool）は、方位の初期化と、新しいローカルオドメトリ・TFの
  記録も確認する。OpenVINSの初期化と出力は手動・自律とも開始条件に含めない。
  VO出力が始まればMission bagの既存トピックとして記録する。
  `/pm/startup/status`（String JSON）で手動と自律の準備状態を確認できる。
- writerの1 Hz `writer_progress.yaml`と実bagサイズを確認し、起動ID変更・記録停止・
  必須topic停止・書込み停滞では安定期間をリセットして許可を取り消す。
  fsync/電源断耐性や個々の画像内容の正しさを保証するものではない。最終保存検証は従来どおり。
- JetsonのMission bagサービスは記録を開始する前に、OAK-DのRGB・左右・深度画像、
  IMUと2系統のCameraInfoを実際に受信できるか確認する。既定で最大35秒待ち、
  期限までに揃わなければ未受信のトピックをログに出して停止する。
  記録開始後の書き込みは引き続き準備監視で確認する。
- 準備完了後、スティック中立のままenableボタンを押して新しい中立指令を送る。
  その後に操縦する。準備完了だけで保持済みのスティック入力を再生しない。
  bag停止では走行出力をゼロにしてIDLEへ戻す。再許可後も新しい中立指令が必要になる。
  自己位置初期化の条件を失った場合は、自律指令の許可を取り消す。
  GUIのCoreだけの再開にbag/走行unitは自動連動しないため、それぞれ開始する。

変更は開発PC側のソース。実機反映・電源投入・衛星取得・jerk・非駆動受入試験は別途必要。
モーター給電OFFやVO未初期化では操縦準備完了にならない。GNSSなしでもそれらを迂回しない。
`/pm/startup/clock`とCore manifestに時刻のsource・GNSS同期/位置利用可否を記録する。
未同期の自動保存名には`_unsynced_<UUID>`を付け、近似日時が同じboot間でも衝突させない。
実行中の時計・座標系は自動で変更せず、GNSS運用への切替は正常停止後に時刻serviceから再開する。
GNSS時刻serviceは`User=nvidia`と補助group`dialout`で動かし、必要な
`CAP_SYS_TIME`だけを`AmbientCapabilities`/`CapabilityBoundingSet`で付与する。
ユーザー全体やPython実行ファイルへの権限付与はしない。helperはroot所有で配置し、
`/usr/bin/python3 -I`で個人領域のmodule/PYTHONPATHを除外して実行する。
`python3-serial`と`python3-yaml`はsystem環境に必要。OS側に導入済みなら再導入は不要。
登録時に同じ条件で依存を検査し、不足時は設定変更前に停止する。
設定済み証拠はsystemdがnvidia所有・0700で用意する`/run/pm-gnss-clock/utc.json`へ
atomic保存する。一般filesystemは`ProtectSystem=strict`、homeはread-onlyとし、
サービスの書込み先をこのruntime directoryに限定する。
この変更の反映にはpm_robot_manager・pm_bringupのbuildとGNSS登録スクリプトの再実行が必要。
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
2. GNSS方式ではUTC確定後にCore・Mission bag・走行制御が開始する。手動操縦は記録安定化と、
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

## GNSSによる稼働中の継続時刻補正

起動前の`pm-gnss-clock.service`は従来どおりUTCを直接設定する。
任意の追加登録で、Core稼働中は`pm-gnss-discipline.service`が既存`/navpvt`
（`ublox_msgs/msg/NavPVT`、約1 Hz）を受け、専用chronydへUnix datagramで渡す。
UARTを追加で開かず、画像やIMUを購読せず、ROS bridgeに時計変更権限は与えない。
chronydは起動直後にnvidiaへ降格し、時計調整権限を保持する。
serviceのUser=nvidiaにより、systemdがruntime/state directoryをnvidia所有・0700にする。
ExecStartPreでchownするだけでは、次のExecでsystemdがUserに合わせて所有者を戻すため不可。
chronydと起動後helperの実行だけに`!`prefixを付け、rootでの初期化を許可する。
`!`はUser/Groupの適用だけを外し、capability制限とfilesystem sandboxは維持する。
chrony 3.5が降格前にrootで作るNAV-PVT入力socketは起動後helperでnvidia所有・0600にする。
root:nvidia・0770のdirectoryではchronyc用socketの所有者検査を通らず、
root所有・0755の入力socketにも非特権bridgeは書けないため、両方の設定が必要である。
helperは登録時にroot所有の/usr/local/libexecへコピーし、起動後だけ実行する。

`config/chrony_gnss.conf`は外部NTP/RTCを使わず、`makestep`や`initstepslew`も
指定しない。16秒の窓（`poll 4`）で毎秒サンプルを中央値フィルタに通し、時計の
進む速さを緩やかに調整する。これは16秒ごとに時計を直接設定する動作ではない。
約1分の窓に変える場合は`poll 6`（64秒）、`filter 32`を候補とする。
変更後は登録scriptを再実行し、次回Core起動から反映する。
最大slew速度は200 ppm（0.2 ms/s）。0.1秒の差を詰めるには、上限の速度で
補正し続けても約500秒（8分20秒）かかるため、起動時の直接補正を併用する。
OS/ROSはUTCを使い、表示だけ既存のAsia/Tokyoで日本標準時になる。

OAKは、起動時に求めた単調時計とROS時計の差を使い続けます。Linuxのslewでは
両時計の進む速さが補正されるため、chronyの収束を待たずにOAKと収録を開始できます。
収録中にOS時刻を直接設定すると両時計の差が変わるため、OAKと他センサのタイム
スタンプの対応が崩れます。起動時の直接設定はCore起動前に行います。
mission bagでは `/pm/startup/clock`、`/pm/clock/discipline`、
`/oak/diagnostics/device_info` を照合してください。これらは起動時の時刻取得、
稼働中のGNSS入力、OAKの換算オフセットのずれをそれぞれ示します。

### 有効性・保留条件と限界

`config/gnss_discipline.yaml`で次を調整する。

| parameter | 既定値 | 意味 |
|---|---:|---|
| `navpvt_topic` | `/navpvt` | 既存GNSS受信nodeの観測 |
| `socket_path` | `/run/pm-gnss-discipline/navpvt.sock` | 専用chronyのSOCK入力 |
| `max_offset_sec` | 0.5 | UTCとOS受信時刻の差の上限[s] |
| `max_accuracy_sec` | 0.1 | NAV-PVTの`t_acc`上限[s]。通信遅延を含まない |
| `transport_delay_sec` | 0.0 | 解epochからcallbackまでの実測済み固定遅延[s]。0は未校正 |
| `stale_after_sec` | 3.0 | サンプル送信途絶を診断する秒数 |

UTC日時・fully resolved/確認flag・精度・年月日を確認し、異なる3 epochが受信単調
時計と整合して進んだ後だけ送信する。測位のRTK FIXは要求しない。
無効UTCや3秒を超える途絶の後は3連続確認をやり直す。重複epochは採用しない。
0.5秒超の差は`large_offset_latched`となり、自動復帰しない。
停止・bag正常保存後に、GNSS bootstrapからやり直す。稼働中の`chronyc makestep`や
時刻差閾値の拡大で回避しない。GNSSなしの推定時刻で起動して後から日時が確定しても、
大きな差を走行中に直接合わせることはない。

診断`/pm/clock/discipline`（`std_msgs/msg/String`、JSON、1 Hz）はMission bagに記録する。
`feeding_chrony`はサンプル送信成功であり、時刻同期成立ではない。
送信成功数、最後のサンプルからの単調時計経過秒、最後の時刻差[s]を出す。
`chrony_unavailable`の場合は`socket_error`にOSの送信エラーも記録する。
GNSS途絶時はchronyへの新規入力が止まり、chronyは過去に推定した周波数補正を維持する。
起動時の`/pm/startup/clock`とbagの`_unsynced_`名は履歴として書き換えない。

PPSなしのNAV-PVTにはシリアル転送・driver・DDS・callback待ちの遅延が含まれる。
中央値フィルタはばらつきを減らせるが固定遅延は除去できない。
精度は実測前であり、ミリ秒精度やセンサ間のハードウェア同期を保証しない。
`transport_delay_sec`は実測根拠のある場合だけ設定する。
秒60の観測は保留するため、うるう秒を含む運用の精度は未検証。
同じROS domainから送られた偽・再生NAV-PVTを完全には識別できないため、
実機Coreとbag再生はdomainを分ける。本bridgeは通常のbag再生launchには含まれず、
`use_sim_time=true`も拒否する。

### Jetsonへの反映（開発PCでは登録しない）

この処理は時計とsystemdを変更するため、車両停止・bag正常保存を先に確認する。
GUIのSTOP等で走行制御、Mission/Debug bag、Coreを正常停止し、さらに次を実行する。
未登録unitの停止エラーは、そのunitが存在しない場合だけ無視してよい。

```bash
sudo systemctl stop pm-gnss-discipline.service pm-gnss-chrony.service pm-gnss-clock.service
# aptによる標準chronyの自動起動に備え、必ずCore等を停止した状態で導入する。
sudo apt-get install chrony python3-serial python3-yaml

cd ~/patasmonkey_ws
source /opt/ros/foxy/setup.bash
source ~/ros2_ws/install/setup.bash
colcon build --packages-select pm_robot_manager pm_bringup --symlink-install
source install/setup.bash
sudo bash scripts/install_jetson_gnss_startup.sh
sudo bash scripts/install_jetson_gnss_discipline.sh
```

登録scriptはCore・bag・モーター制御を起動しない。次回のCore開始に連動して
専用chronyとbridgeが起動・停止する。通常の`chrony.service`、timesyncd、ntpは
二重補正を防ぐため停止・disableする。既存`/etc/chrony/chrony.conf`は上書きしない。
登録時の元の有効/稼働状態と専用設定は`/var/backups/pm-gnss-discipline/`へ保存する。
時計補正サービスの障害はCoreの必須依存にはせず、手動運用を妨げない。

起動後の確認は次で行う（Core自体の起動は既存GUI/boot運用に従う）。

```bash
systemctl status pm-gnss-chrony.service pm-gnss-discipline.service
sudo chronyc -h /run/pm-gnss-discipline/chronyd.sock sources -v
sudo chronyc -h /run/pm-gnss-discipline/chronyd.sock tracking
ros2 topic echo /pm/clock/discipline
journalctl -u pm-gnss-chrony.service -u pm-gnss-discipline.service
```

`sources`の`#* GNSS`は参照源選択、`tracking`は残差・周波数補正を示す。
CPU/メモリはこの2 unitを含む全計算系で後日実測する。現段階では計測値を断定しない。
継続補正だけを外す場合はCore停止後に専用drop-in
`/etc/systemd/system/start-pm.service.d/pm-gnss-discipline.conf`を退避し、
`sudo systemctl daemon-reload`する。起動前bootstrapの設定は残る。

### 時計を変更しない開発PC試験

Foxyコンテナでpackageをbuild/sourceした後、専用domainで次を実行する。
`gnss_discipline_smoke.py`はchrony 3.5の起動時確認のためrootで実行し、
chronydとROS bridgeの両方をdeveloperへ降格する。`-x`を必ず指定するためOS時計は変更しない。
合成publisher（root）との異UID通信にSHM制約が混ざらないよう、試験内のROSはUDPを使う。
`--reproduce-old-permissions`を追加すると旧所有者設定の拒否を再現する。
本番unitや実機センサは起動しない。

```bash
# コンテナ内、chronyバイナリが利用可能な場合
ROS_DOMAIN_ID=91 python3 src/pm_robot_manager/test/gnss_discipline_smoke.py \
  --chronyd /usr/sbin/chronyd --chronyc /usr/bin/chronyc --chrony-user developer
```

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
