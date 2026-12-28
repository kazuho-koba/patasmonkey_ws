"""OccupancyGridのhazardを円形footprintで保守的に拡張する軽量なMPPI入力。

地形融合・意味認識は行わない。変換済みの原点XY/yawはPathと同一frame。
膨張はmap受信時だけ実施し、候補の評価時は配列参照だけにする。
"""
import math
from functools import lru_cache
import numpy as np
import cv2


@lru_cache(maxsize=100)
def _fractions(pieces):
    """分割数が同じ区間では補間係数を共有する。呼び出し側での変更は禁止する。"""
    values = np.linspace(0., 1., pieces + 1)
    values.flags.writeable = False
    return values


class TerrainCost:
    def __init__(self,data,width,height,resolution,origin,radius,lethal=100,margin_m=None):
        if not 0<width<=2048 or not 0<height<=2048 or width*height!=len(data):
            raise ValueError('hazard mapの寸法・data長が不正')
        if not all(math.isfinite(v) for v in (resolution,radius,*origin)) or resolution<=0 or radius<=0:
            raise ValueError('hazard mapの解像度・原点・footprintが不正')
        # 旧Python呼出しは未指定時のみ1セル分を維持。通常nodeはm単位の設定を明示する。
        if margin_m is None:margin_m=resolution
        if not math.isfinite(margin_m) or margin_m<0:raise ValueError('追加余裕は非負の有限値[m]が必要')
        self.margin_m=float(margin_m);self.inflation_radius=radius+self.margin_m
        raw=np.asarray(data,dtype=np.int16).reshape(height,width)
        if np.any((raw< -1)|(raw>100)):raise ValueError('hazardは-1または0〜100が必要')
        if not 1<=lethal<=100:raise ValueError('lethal閾値は1〜100が必要')
        self.res=resolution;self.origin=origin;self.width=width;self.height=height
        # unknownとmap外は通行可能と推定しない。100以上は候補不採用。
        raw=np.where((raw<0)|(raw>=lethal),100,raw)
        # 追加余裕は解像度に連動させず、障害物・unknownの両方へ同じm幅で適用する。
        reach=self.inflation_radius;cells=int(math.ceil(reach/resolution))
        if cells>100:raise ValueError('hazard解像度に対してfootprintが大きすぎます')
        padded=np.pad(raw,cells,constant_values=100);expanded=np.zeros_like(raw)
        for dy in range(-cells,cells+1):
            for dx in range(-cells,cells+1):
                # 0.3 m / 0.1 m等の境界を丸め誤差で1セル縮めない。
                if math.hypot(dx,dy)*resolution<=reach+resolution*1e-9:
                    np.maximum(expanded,padded[cells+dy:cells+dy+height,cells+dx:cells+dx+width],out=expanded)
        self.grid=expanded
        # map更新時に一度だけ距離変換する。膨張済み禁止領域（unknown・map外含む）
        # からの余裕[m]を保持し、候補数×予測stepで距離探索を繰り返さない。
        free=np.pad(expanded<100,1,constant_values=False)
        self.clearance_grid=np.maximum(0.,cv2.distanceTransform(free.astype(np.uint8),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)[1:-1,1:-1]*resolution-resolution)

        self._cos = math.cos(origin[2])
        self._sin = math.sin(origin[2])

    def _indices(self, x, y):
        """経路座標を地図の行・列に変換し、地図内の点を区別する。"""
        dx = np.asarray(x) - self.origin[0]
        dy = np.asarray(y) - self.origin[1]
        c, s = self._cos, self._sin
        if c == 1. and s == 0.:
            # 地図軸が一致するときだけ回転を省く。異なる形状の入力も同じ格子に展開する。
            if dx.shape != dy.shape:
                dx, dy = np.broadcast_arrays(dx, dy)
            ix = np.floor(dx/self.res).astype(np.int64)
            iy = np.floor(dy/self.res).astype(np.int64)
        else:
            ix = np.floor((c*dx+s*dy)/self.res).astype(np.int64)
            iy = np.floor((-s*dx+c*dy)/self.res).astype(np.int64)
        inside = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        # 範囲外の点は配列参照時だけ原点に置き換え、判定には必ずマスクを使う。
        if inside.all():
            return iy, ix, inside
        return np.where(inside, iy, 0), np.where(inside, ix, 0), inside

    def sample(self, x, y):
        """車体の占有範囲内で最大の地形コストを返す。地図外は通行不可とする。"""
        row, col, inside = self._indices(x, y)
        return np.where(inside, self.grid[row, col], 100)

    def _risk(self, row, col, inside, preferred_m):
        # 距離変換後の値は非負なので、不足率の上限は常に1。
        distance = self.clearance_grid[row, col]
        return np.where(inside, np.maximum(1. - distance / preferred_m, 0.), 1.)

    def clearance_risk(self, x, y, preferred_m):
        """希望する離隔距離に対する不足率。希望距離以上は0、地図外は1。"""
        if preferred_m <= 0:
            return np.zeros_like(np.asarray(x), dtype=float)
        # 採用軌道の再検査では1点ずつ調べるため、配列の生成を避ける。
        if type(x) is float and type(y) is float and math.isfinite(x) and math.isfinite(y):
            dx, dy = x-self.origin[0], y-self.origin[1]
            ix = math.floor((self._cos*dx+self._sin*dy)/self.res)
            iy = math.floor((-self._sin*dx+self._cos*dy)/self.res)
            if not (0 <= ix < self.width and 0 <= iy < self.height):
                return 1.
            return max(0., 1. - float(self.clearance_grid[iy, ix])/preferred_m)
        return self._risk(*self._indices(x, y), preferred_m)

    def segment(self, x0, y0, x1, y1):
        """隣り合う予測点の間を最大半セル間隔で検査し、最大コストを返す。"""
        return self.segment_and_risk(x0, y0, x1, y1, None)[0]

    def segment_and_risk(self, x0, y0, x1, y1, preferred_m):
        """全候補の区間をまとめて検査し、終点のセル番号を離隔評価にも使う。"""
        x0, y0 = np.asarray(x0), np.asarray(y0)
        dx, dy = np.asarray(x1) - x0, np.asarray(y1) - y0
        distance = float(np.max(np.hypot(dx, dy)))
        pieces = max(1, int(math.ceil(distance / (self.res * .5))))
        if pieces > 100:
            raise ValueError('hazard検査のstep間隔が大きすぎます')
        # 先頭の軸を区間内の標本点とする。細かい地図でも一時配列が膨らまないよう、
        # 一度に処理する標本点数を制限し、候補ごとに最大値を引き継ぐ。
        fractions = _fractions(pieces)
        shape = np.broadcast(dx, dy).shape
        batch = max(1, 16384 // max(1, np.broadcast(dx, dy).size))
        cost = np.zeros(shape, dtype=float)
        for start in range(0, pieces + 1, batch):
            t = fractions[start:start + batch].reshape((-1,) + (1,) * len(shape))
            x, y = x0 + dx * t, y0 + dy * t
            row, col, inside = self._indices(x, y)
            values = np.where(inside, self.grid[row, col], 100)
            np.maximum(cost, values.max(axis=0), out=cost)
        if preferred_m is None:
            return cost, None
        if preferred_m <= 0:
            return cost, np.zeros_like(cost)
        # 浮動小数点の丸めで補間終点と予測点がセル境界を挟む場合がある。
        # この場合だけ、離隔は元の予測点で再計算して従来の判定を保つ。
        if not (np.array_equal(x[-1], x1) and np.array_equal(y[-1], y1)):
            return cost, self.clearance_risk(x1, y1, preferred_m)
        return cost, self._risk(row[-1], col[-1], inside[-1], preferred_m)
