"""画像内評価を空間保持する有限grid。未知は安全値へ変換しない。

解除はN観測窓の有効高さ平均を使う。欠測のみの窓では記録を解除しunknownへ戻す。
これは物体不存在・ノイズの証明ではない。通常gridとは別実装。
"""
from collections import deque
import numpy as np
from pm_perception.terrain_features import compute_terrain_features


class IndependentObstacles:
    def __init__(self, resolution=.1, size=8., height=.08, window=3,
                 min_points=3,
                 count_ratio=.75, ground_tolerance=.03,
                 retention_mode='odom_aligned', forward_offset_m=0., keep_component_costs=False):
        if not np.isfinite([resolution,size,height,window,min_points,count_ratio,ground_tolerance]).all():
            raise ValueError('parameterは有限値が必要')
        if not 0<count_ratio<=1 or ground_tolerance<=0:raise ValueError('解除品質条件が不正')
        if resolution<=0 or size<=0 or height<=0 or window<1 or min_points<1:
            raise ValueError('grid／閾値／窓／点数は正値が必要')
        self.res=resolution;self.width=int(round(size/resolution));self.height=self.width
        if retention_mode not in ('odom_aligned','body_aligned'):
            raise ValueError('保持方式はodom_alignedまたはbody_alignedです')
        if not np.isfinite(forward_offset_m) or abs(forward_offset_m)>self.width*resolution/2:
            raise ValueError('前方offsetはmap半辺以内の有限値[m]が必要です')
        self.size=self.width*resolution
        self.retention_mode=retention_mode;self.forward_offset_m=forward_offset_m
        self.retention_corners=None
        self.keep_component_costs=keep_component_costs
        self.limit=height;self.window=window;self.min_points=min_points
        self.count_ratio=count_ratio;self.ground_tolerance=ground_tolerance
        self.cells={};self.origin=np.zeros(2);self.last_stamp=-1
        self.counters=dict(hits=0,cleared=0)

    def _clear_support_valid(self, features, row, col):
        """解除用の高さの基準として、局所平面の係数が有限であることを確認する。

        step用の前後セルが不足していても、局所平面からの高さを解除窓に使える。
        最大相対高さ、点数、過去の最小zとの差は呼び出し側で確認する。
        """
        return all(np.isfinite(features[k][row,col]) for k in ('plane_a','plane_b','plane_c'))

    def retention_window(self, center, yaw):
        """保持領域と、それを包むodom軸固定の配列範囲を撮像時刻のposeから求める。

        body_alignedではセル中心を車体系へ変換して正方形内外を判定する。
        高さや履歴を回転・補間せず、同じ絶対XYセルの状態を再利用する。
        配列は現在の外接矩形だけを確保し、外側の角部分はunknownのままにする。
        """
        center=np.asarray(center[:2],dtype=float)
        if not np.isfinite(center).all() or not np.isfinite(yaw):
            raise ValueError('保持領域のposeは有限値が必要です')
        half=self.size/2
        if self.retention_mode=='odom_aligned':
            # 従来の丸めと原点を完全に維持。offsetはこの方式では適用しない。
            self.width=self.height=int(round(self.size/self.res))
            origin=np.floor(center/self.res).astype(int)-self.width//2
            self.retention_corners=origin*self.res+np.array([[0,0],[self.size,0],
                [self.size,self.size],[0,self.size]])
            mask=np.ones((self.height,self.width),dtype=bool)
        else:
            c,s=np.cos(yaw),np.sin(yaw)
            rotation=np.array([[c,-s],[s,c]])
            local=np.array([[-half,-half],[half,-half],[half,half],[-half,half]])
            local[:,0]+=self.forward_offset_m
            self.retention_corners=local@rotation.T+center
            origin=np.floor(self.retention_corners.min(axis=0)/self.res).astype(int)
            upper=np.ceil(self.retention_corners.max(axis=0)/self.res).astype(int)
            self.width,self.height=map(int,upper-origin)
            dx=(origin[0]+np.arange(self.width)+.5)*self.res-center[0]
            dy=(origin[1]+np.arange(self.height)+.5)*self.res-center[1]
            forward=c*dx[None,:]+s*dy[:,None]-self.forward_offset_m
            lateral=-s*dx[None,:]+c*dy[:,None]
            # 半開区間で境界セルを一意に選ぶ。1nmだけ境界を揃え、直角旋回時の
            # sin/cos丸めによる採否の揺れを防ぐ（実質的な領域拡大ではない）。
            mask=(forward>=-half-1e-9)&(forward<half-1e-9)&(lateral>=-half-1e-9)&(lateral<half-1e-9)
        self.origin=origin*self.res
        return origin,mask

    def update(self, points, camera, center, stamp, yaw=0., slope=20., rough=.03, step=.07):
        """点はodom座標[m]。同じ撮像stampのcamera位置とbase中心を入力する。"""
        if stamp<=self.last_stamp:raise ValueError('画像stamp逆行。nodeを再起動してください')
        self.last_stamp=stamp
        points=np.asarray(points,dtype=float);camera=np.asarray(camera,dtype=float)
        if points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(camera).all():
            raise ValueError('有限のcameraとNx3点が必要')
        # 変換した全点が有限なら、行ごとのマスク作成と全点のコピーを省く。
        finite = np.isfinite(points)
        if not finite.all():
            points = points[finite.all(axis=1)]
        origin,retained=self.retention_window(center,yaw)
        # 画像内で共通の原点をセル単位の整数で取り出し、セルごとの配列参照を減らす。
        # 外接矩形の内側でも、車体の向きに応じた保持領域から外れたセルは破棄する。
        ox, oy = map(int, origin)
        self.cells = {
            key: state for key, state in self.cells.items()
            if ox <= key[0] < ox + self.width and oy <= key[1] < oy + self.height
            and retained[key[1] - oy, key[0] - ox]
        }
        # XYを別々に処理し、点ごとに2列の中間配列を作るコストを避ける。
        ix = np.floor(points[:, 0]/self.res).astype(int) - origin[0]
        iy = np.floor(points[:, 1]/self.res).astype(int) - origin[1]
        inside = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        if inside.all():
            inside = retained[iy, ix]
        else:
            inside[inside] = retained[iy[inside], ix[inside]]
        if inside.all():
            q = points
        else:
            q, ix, iy = points[inside], ix[inside], iy[inside]
        slots = iy*self.width + ix
        total=self.width*self.height
        low=np.full(total,np.inf);high=np.full(total,-np.inf)
        # 同じセルの点を連続させて、最小値・最大値・残差の最大値を一括で求める。
        # 安定ソートによりセル内の点の順序を保ち、空の画像では集約を省く。
        order = np.argsort(slots, kind='stable')
        sorted_slots = slots[order]
        starts = np.flatnonzero(np.r_[True, np.diff(sorted_slots) != 0]) if len(slots) else np.empty(0, dtype=int)
        occupied = sorted_slots[starts]
        heights = q[order, 2]
        low[occupied] = np.minimum.reduceat(heights, starts)
        high[occupied] = np.maximum.reduceat(heights, starts)
        count=np.bincount(slots,minlength=total);low[count==0]=np.nan
        shape=(self.height,self.width);z=low.reshape(shape)
        # 現画像で観測したセルを囲む矩形内だけで局所平面を計算する。
        # 矩形外の高さは全て未観測で、3×3の近傍集計には寄与しない。
        rows, cols = np.nonzero(count.reshape(shape))
        if rows.size:
            region = np.s_[rows.min():rows.max()+1, cols.min():cols.max()+1]
        else:
            # 欠測の画像でも解除窓を進めるため、更新処理は続行する。
            region = np.s_[:1, :1]
        local = z[region]
        features = compute_terrain_features(
            local, np.where(np.isfinite(local), 0., np.nan), self.res, 3., 1, 5,
            slope, rough, step, heading_yaw=yaw, step_min_side_neighbors=2,
            include_diagnostics=True)
        f = {}
        for name in ('plane_a', 'plane_b', 'plane_c', 'slope_deg', 'roughness', 'step_height'):
            f[name] = np.full(shape, np.nan, dtype=features[name].dtype)
            f[name][region] = features[name]
        # 点ごとのXYで平面高さを評価。急斜面だから高点情報を捨てるgateは加えない。
        a=f['plane_a'].ravel();b=f['plane_b'].ravel();c=f['plane_c'].ravel()
        # 同じセルに入った点は中心座標を共有する。残差は各点のXYで評価する。
        center_x = self.origin[0] + (np.arange(self.width) + .5)*self.res
        center_y = self.origin[1] + (np.arange(self.height) + .5)*self.res
        residual = q[:,2] - (a[slots]*(q[:,0]-center_x[ix])
                             + b[slots]*(q[:,1]-center_y[iy]) + c[slots])
        maximum=np.full(total,-np.inf);maximum[occupied] = np.maximum.reduceat(residual[order], starts)
        # 平面不成立時にもraw幅による危険を保持する。raw幅だけでfreeにはしない。
        danger=(maximum>=self.limit)|((high-low)>=self.limit)
        # 3指標の閾値判定とコスト化は画像内の観測セルをまとめて計算する。
        # 指標が揃わない場合も、有効な指標が閾値以上なら危険値100を保持する。
        observed = np.flatnonzero(count)
        cues = np.column_stack([f[name].ravel()[observed]
                                for name in ('slope_deg', 'roughness', 'step_height')])
        known = np.isfinite(cues)
        scores = cues / np.array([slope, rough, step])
        all_known = known.all(axis=1)
        exceeds = np.any(known & (scores >= 1), axis=1)
        costs = np.full(len(observed), -1, dtype=int)
        costs[all_known] = np.rint(np.clip(scores[all_known].max(axis=1), 0, 1) * 100)
        costs[exceeds] = 100
        if self.keep_component_costs:
            component_costs = np.zeros(known.shape, dtype=int)
            component_costs[known] = np.rint(np.clip(scores[known], 0, 1) * 100)
        for index, slot in enumerate(observed):
            yy, xx = divmod(int(slot), self.width)
            key = (ox + xx, oy + yy)
            state = self.cells.get(key)
            if state is None:
                state = dict(obstacle=-1, terrain=-1, active=False, confirmed=False,
                             hits=0, lows=deque(maxlen=self.window))
                self.cells[key] = state
            if self.keep_component_costs:
                components = state.setdefault('components', [-1, -1, -1])
                for i in np.flatnonzero(known[index]):
                    components[i] = int(component_costs[index, i])
            if costs[index] >= 0:
                state['terrain'] = int(costs[index])
            if danger[slot]:
                self.counters['hits']+=1;state['active']=True;state['obstacle']=100
                state['lows'].clear();state['lows'].append(max(self.limit,float(maximum[slot])) if np.isfinite(maximum[slot]) else float(high[slot]-low[slot]));state['hits']+=1
                # 同セルでの支持回数は診断値。旧試験の群track確認とは区別する。
                state['confirmed']=state['hits']>=self.window
                state['ground']=float(low[slot]);state['points']=int(count[slot])
                # 解除判定は観測窓の地面高さと点数を使う。危険セルの代表点は保持しない。
            elif not state['active'] and all_known[index] and count[slot]>=self.min_points:
                state['obstacle']=0
        # 各受理画像につき一つの窓要素。欠測を0mには変換しない。
        for key,state in self.cells.items():
            if not state['active']:continue
            # 絶対セル座標から現在の地図の添字を求め、未観測の危険セルも解除判定に含める。
            ix, iy = key[0] - ox, key[1] - oy
            slot = iy * self.width + ix
            if danger[slot]:continue
            good=(count[slot]>=max(self.min_points,int(np.ceil(self.count_ratio*state['points'])))
                  and np.isfinite(maximum[slot])
                  and abs(low[slot]-state['ground'])<=self.ground_tolerance
                  and self._clear_support_valid(f,iy,ix))
            current=max(0.,float(maximum[slot])) if good else None
            state['lows'].append(current)
            if len(state['lows'])<self.window:continue
            valid=[v for v in state['lows'] if v is not None]
            if not valid or np.mean(valid)<self.limit*.995:
                state.update(active=False,obstacle=0 if good else -1,
                             confirmed=False,hits=0)
                self.counters['cleared']+=1
        return len(observed)

    def costs(self):
        """同一originの独立cost配列。未知セル・領域外を0で埋めない。"""
        obstacle=np.full((self.height,self.width),-1,dtype=np.int8)
        terrain = obstacle.copy()
        # セル座標と同じ整数格子へ原点を丸め、配列の添字は整数の差で求める。
        ox, oy = map(int, np.rint(self.origin / self.res))
        for (x, y), state in self.cells.items():
            obstacle[y - oy, x - ox] = state['obstacle']
            terrain[y - oy, x - ox] = state['terrain']
        return obstacle,terrain

    def component_costs(self, indices):
        """指定した指標を現行マップの寸法と原点で配信用配列にする。"""
        layers={i:np.full((self.height,self.width),-1,dtype=np.int8) for i in indices}
        if not layers:
            return layers
        ox,oy=np.rint(self.origin/self.res).astype(int)
        for (x,y),state in self.cells.items():
            components=state.get('components')
            if components is not None:
                for i,layer in layers.items():
                    layer[y-oy,x-ox]=components[i]
        return layers
