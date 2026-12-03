"""既知の高さ・欠測・片側supportで解除条件緩和の境界を確認する。"""
import numpy as np
import pytest
from pm_evaluation.obstacle_clear_experiment import ObstacleClearExperiment
from pm_perception.independent_obstacles import IndependentObstacles


def surface(one_sided=False, height=0., count=3):
    """セル中心の水平面。片側のみでも平面fitの５セル以上は確保する。"""
    xs=(-1,0) if one_sided else (-1,0,1)
    return np.array([[(x+.5)*.1,(y+.5)*.1,height]
                     for x in xs for y in (-1,0,1) for _ in range(count)])


def update(model, points, stamp):
    model.update(points,[0,0,.4],[0,0],stamp)


def test_one_sided_low_observation_relaxes_only_clear():
    a=ObstacleClearExperiment();b=ObstacleClearExperiment(relaxed=True)
    for m in (a,b):update(m,np.vstack((surface(),[[.05,.05,.2]])),1)
    for stamp in (2,3):
        for m in (a,b):update(m,surface(True),stamp)
    assert a.cells[(0,0)]['obstacle']==100
    assert b.cells[(0,0)]['obstacle']==0
    check=b.checks[(0,0)]
    assert check['plane'] and not check['strict'] and not check['step_valid']
    event=next(e for e in b.events if e['cell_x']==e['cell_y']==0)
    assert event['valid_count']==3  # 高点１回＋低い再観測２回の窓
    # 初回のfree条件は変更しない。同じ片側平面だけを新規観測してもunknown。
    new=ObstacleClearExperiment(relaxed=True);update(new,surface(True),1)
    assert new.cells[(0,0)]['obstacle']==-1
    # 緩和後も再出現した危険は初回から反映する。
    update(b,np.vstack((surface(True),[[.05,.05,.2]])),4)
    assert b.cells[(0,0)]['obstacle']==100


@pytest.mark.parametrize('kind,height',[('raw_height',.08),('raw_height',.1),('raw_height',.2),
                                      ('plane_height',.1),('plane_height',.2)])
def test_persistent_obstacle_is_never_cleared(kind,height):
    """垂直な高さ幅と、周囲より高い上面（幅ゼロ）の両方を保持する。"""
    for relaxed in (False,True):
        m=ObstacleClearExperiment(relaxed=relaxed)
        if kind=='raw_height':p=np.array([[.05,.05,0.],[.05,.05,height]])
        else:
            p=surface();p[(p[:,0]>.0)&(p[:,0]<.1)&(p[:,1]>.0)&(p[:,1]<.1),2]=height
        for stamp in range(1,8):
            update(m,p,stamp)
            assert m.cells[(0,0)]['obstacle']==100


@pytest.mark.parametrize('failure',['no_plane','few_points','shifted_z'])
def test_common_quality_failures_do_not_become_free(failure):
    """平面不成立・点数不足・高さ基準差は緩和しても受理しない。"""
    for relaxed in (False,True):
        m=ObstacleClearExperiment(relaxed=relaxed)
        update(m,np.vstack((surface(),[[.05,.05,.2]])),1)
        p=(np.array([[.05,.05,0.]]*3) if failure=='no_plane' else
           surface(True,count=2) if failure=='few_points' else surface(True,height=.1))
        for stamp in (2,3,4):
            update(m,p,stamp)
            assert m.cells[(0,0)]['obstacle']!=0
        # 全欠測窓でunknownへ戻すのは従来仕様のまま。
        assert m.cells[(0,0)]['obstacle']==-1


def test_fully_observed_flat_reobservation_matches_baseline():
    for relaxed in (False,True):
        m=ObstacleClearExperiment(relaxed=relaxed)
        update(m,np.vstack((surface(),[[.05,.05,.2]])),1)
        update(m,surface(),2);update(m,surface(),3)
        assert m.cells[(0,0)]['obstacle']==0


def test_upper_surface_can_false_clear_when_true_ground_is_hidden():
    """不都合の再現テスト。平面成立だけでは真の路面を保証できない。

    実際の路面z=0に対し、物体の上面z=.2だけが周辺に見えている状況を作る。
    初回は上面より高い点も観測して危険を記録。その点が見えなくなっても
    物体上面は残っているが、仮方式はfreeへ解除する。テスト成功は安全性の肯定ではない。
    """
    models=[ObstacleClearExperiment(),ObstacleClearExperiment(relaxed=True)]
    for m in models:
        update(m,np.vstack((surface(height=.2),[[.05,.05,.4]])),1)
        assert m.cells[(0,0)]['obstacle']==100
        update(m,surface(True,height=.2),2)
        update(m,surface(True,height=.2),3)
    assert models[0].cells[(0,0)]['obstacle']==100
    assert models[1].cells[(0,0)]['obstacle']==0


def test_production_default_accepts_one_sided_plane_for_clear():
    """通常のクラスでも、前後supportが不足する低い再観測で解除する。"""
    model=IndependentObstacles()
    update(model,np.vstack((surface(),[[.05,.05,.2]])),1)
    update(model,surface(True),2)
    update(model,surface(True),3)
    assert model.cells[(0,0)]['obstacle']==0
