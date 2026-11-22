# 障害物解除の周辺観測条件を緩和するオフライン試験

`ObstacleClearExperiment`は`IndependentObstacles`を継承した検証専用クラス。
通常producerやGUIからは呼ばれず、運用YAML・既定の解除条件を変更しない。
`pm_perception`には解除用support条件を差し替える小さなメソッドだけを分離し、
通常のメソッドは従来どおりslope・roughness・step全ての成立を要求する。

|項目|現行対照|仮方式|
|---|---|---|
|解除用の周辺条件|３指標が全て有限|局所平面の３係数が全て有限|
|最大相対高さが有限|必要|必要|
|最低点数・点数比・最小z整合性|維持|維持|
|N観測窓・欠測の扱い|維持|維持|
|新観測による危険の即時反映|維持|維持|
|初回の障害物なし判定|３指標成立が必要|変更なし|

step前後supportがないが平面は求まる画像を、低い再観測として使う変更だけを比較する。
地形の閾値は変更しない。局所平面が必ず路面とは限らず、仮方式の安全性を保証するものではない。
テストには物体上面を路面基準として使ってしまう誤解除の反例も含む。
テスト成功はその問題を再現できたことを意味し、安全性の肯定ではない。

## 実行

開発PCではFoxyコンテナ内で、ROS→外部workspace→main workspaceの順でsourceする。
新しいPythonクラスを使うため`pm_perception`と`pm_evaluation`をビルドする。
通常stackやセンサを起動せず、bagから直接画像を読み、実mapperが保存した撮像時刻TFを使う。

```bash
colcon build --symlink-install --packages-select pm_perception pm_evaluation
source install/setup.bash
python3 src/pm_evaluation/tools/compare_obstacle_clear_support.py \
  bags/rosbag2_2026_07_26-09_17_38 \
  --trace notes/reports/perception/20261106_221240_stride_unknown_assets/trace/mapper_trace.jsonl \
  --config src/pm_config/config/planner_perception.yaml \
  --output /tmp/new_clear_support_comparison
```

出力先は未作成のディレクトリを指定する。設定は再現のためコピーして固定するのが望ましい。
保存TFと同じbag、カメラ、画像サイズを使う。任意の別bagへ旧traceを流用しない。
このスクリプトはlive可視化やROS parameter切替の機能ではない。

## 出力の意味

- `summary.json`：距離帯のfree／unknown／black、通過footprint、解除件数。
- `snapshots.csv`：各評価時点の距離帯ごとの分母と分類件数。
- `footprints.csv`：0.25mごとの実績pose、幅0.45m×長さ0.55mの長方形セルを、通過前の情報だけで評価。
- `differences.csv`：画像ごとに現行の黒がfree／unknownへ変化した数など。時系列のセルサンプル数で、一意セル数ではない。
- `clear_events.jsonl`：両方式の解除イベント、窓内高さ、有効観測数、平面support・前後support。
- `reappearances.json`：仮方式だけがfreeへ解除した後、同じセルで初めて危険を再観測した時刻。

追加解除の件数はイベント数で、同じセルを反復して含む。
N窓の有効高さには、初回の高点観測値も残り得る。valid_countは低い再観測の回数と同じではない。
再検出はdepthや姿勢の変動でも起こるため、それだけで実物の誤解除と断定しない。
即時検出が一致しても、解除中に見逃した実物がないことの保証にはならない。

通常運用へ採用するには、既知障害物の上面・片側観測・遮蔽を含めた評価が別途必要。
