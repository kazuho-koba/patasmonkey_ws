"""プランナーの入力地図を、セルの境界を保った俯瞰画像に変換する。"""
import numpy as np

from pm_planner.perception_input import select_costs


# 0、50、100を緑、黄、赤に対応させ、未知は末尾の灰色に割り当てる。
_COLORS = np.array([[47, 180, 111], [255, 207, 63], [232, 59, 61]])
PALETTE = np.empty((102, 3), dtype=np.uint8)
for channel in range(3):
    PALETTE[:101, channel] = np.interp(np.arange(101), [0, 50, 100], _COLORS[:, channel])
PALETTE[101] = [87, 100, 117]


def render_assessment(message, layer, mode, lethal):
    """車体幅の考慮前の各セルを色に変換する。地図の上方向は格子の正のY軸。"""
    w, h = message.info.width, message.info.height
    if message.schema_version != 1 or not w or not h:
        raise ValueError('未対応の地図形式または空の地図です')
    if not np.isfinite(message.info.resolution) or message.info.resolution <= 0:
        raise ValueError('地図の解像度が不正です')
    # 最終評価ではプランナーと同じ未知・危険判定を使う。個別表示にも同じ検証を適用する。
    costs = select_costs(message.obstacle_cost, message.terrain_cost, w*h,
                         mode if layer == 'final' else 'obstacle_only', lethal)
    if layer == 'terrain':
        if not len(message.terrain_cost):
            raise ValueError('路面評価が配信されていません')
        costs = np.asarray(message.terrain_cost)
    # ROSでは左下、Qtでは左上が原点。未知の値-1はパレットの末尾を指す。
    return PALETTE[costs.reshape(h, w)[::-1]]
