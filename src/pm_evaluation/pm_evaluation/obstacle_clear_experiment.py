"""解除の周辺観測条件だけを差し替えるオフライン専用の仮実装。

ROS nodeや通常運用YAMLへは接続しない。初回free、危険判定、窓と品質条件は
本実装を共用し、解除時のstep前後support依存を外す効果だけを比較する。
"""
import numpy as np
from pm_perception.independent_obstacles import IndependentObstacles


class ObstacleClearExperiment(IndependentObstacles):
    def __init__(self, *args, relaxed=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.relaxed=relaxed
        self.checks={};self.events=[];self.danger_keys=set()

    def _clear_support_valid(self, features, row, col):
        """点数・最大相対高さ・最小zの共通条件を通ったセルだけがここに来る。

        仮方式も局所平面の係数が全て有限であることを要求する。欠測を平面ゼロに
        置換しない。strict側の条件も記録し、追加受理の理由を事後確認できるようにする。
        """
        strict=all(np.isfinite(features[k][row,col]) for k in ('slope_deg','roughness','step_height'))
        plane=super()._clear_support_valid(features,row,col)
        key=tuple(np.rint(self.origin/self.res).astype(int)+[col,row])
        self.checks[key]=dict(strict=bool(strict),plane=bool(plane),
            support=int(features['support_count'][row,col]),
            forward=int(features['step_support_forward'][row,col]),
            rear=int(features['step_support_rear'][row,col]),
            slope_valid=bool(np.isfinite(features['slope_deg'][row,col])),
            roughness_valid=bool(np.isfinite(features['roughness'][row,col])),
            step_valid=bool(np.isfinite(features['step_height'][row,col])),
            residual_rms=float(features['residual_rms'][row,col]) if plane else None)
        return plane if self.relaxed else strict

    def update(self, *args, **kwargs):
        """解除と空間破棄を区別し、窓内の実際の有効観測数も保存する。"""
        before={key:state['obstacle'] for key,state in self.cells.items() if state['active']}
        self.checks={};self.events=[]
        result=super().update(*args, **kwargs)
        # 危険の観測時は窓が単一の閾値以上の値へ再初期化される。通常処理には
        # 計測を追加せず、試験側だけで現在画像の危険セルを復元する。
        self.danger_keys={key for key,state in self.cells.items() if state['active']
            and len(state['lows'])==1 and state['lows'][0]>=self.limit}
        for key in before:
            state=self.cells.get(key)
            if state is None or state['active']:continue
            window=list(state['lows']);valid=[x for x in window if x is not None]
            self.events.append(dict(stamp_ns=int(self.last_stamp),cell_x=int(key[0]),cell_y=int(key[1]),
                to=int(state['obstacle']),window=window,valid_count=len(valid),
                mean_height=float(np.mean(valid)) if valid else None,
                current_support=self.checks.get(key)))
        return result
