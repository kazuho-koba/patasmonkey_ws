#!/usr/bin/env python3
"""同じbag画像・使用TFで、解除の３指標条件と平面条件だけをA/B比較する。

通常起動には接続しない。瞬間の危険検出が一致することを画像ごとに検査し、
解除が早まったセルの窓、局所平面support、再検出をオフラインだけで保存する。
"""
import argparse
from collections import Counter
import csv
import hashlib
import inspect
import json
from pathlib import Path

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from evaluate_single_depth_terrain import messages,stamp_ns
from evaluate_independent_depth_frames import recorded_transform,pose_for_footprint
from evaluate_frame_feature_coverage import footprint_cells
from sweep_pixel_stride_coverage import coverage,BANDS
from pm_evaluation.obstacle_clear_experiment import ObstacleClearExperiment
from pm_perception.independent_obstacles import IndependentObstacles
from pm_perception.depth_projection import sampled_points,transform_points
from pm_perception.mapper_replay_trace import load_mapper_trace


def write_csv(path,rows):
    """集計の分母を監査できるよう、率だけでなく件数を保存する。"""
    with path.open('w') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag');parser.add_argument('--trace',required=True)
    parser.add_argument('--config',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    meta,frames,snapshots=load_mapper_trace(args.trace);p=meta['parameters']
    cfg=yaml.safe_load(Path(args.config).read_text())['/**']['ros__parameters']
    models={name:ObstacleClearExperiment(cfg['resolution'],cfg['map_size_x'],cfg['hazard_obstacle_height_limit'],
        cfg['confirmation_window'],cfg['clear_min_points'],cfg['clear_count_ratio'],cfg['clear_ground_tolerance'],
        retention_mode=cfg['map_retention_mode'],forward_offset_m=cfg['map_forward_offset_m'],relaxed=relaxed)
        for name,relaxed in (('baseline',False),('plane_only',True))}
    selected={row['last_image_stamp_ns'] for row in snapshots}
    # 実績経路は25cm以上移動したposeを選び、該当時刻より前の観測だけで評価する。
    path=[]
    for stamp,frame in frames.items():
        b=frame['base_to_map'];pose=pose_for_footprint(stamp,b['translation']+b['quaternion'])
        if not path or np.hypot(pose[1]-path[-1][1],pose[2]-path[-1][2])>=.25:path.append(pose)
    cursor=0;seen=[];rows=[];footprints=[];diff_rows=[]
    stats={name:Counter() for name in models};pending={};reappearances=[]
    total=Counter();unique_added=set();valid_hist=Counter()

    def emit(pose):
        cells=footprint_cells(pose,cfg['resolution'],.45,.55)
        for name,model in models.items():
            values=[model.cells.get(key,{}).get('obstacle',-1) for key in cells]
            footprints.append(dict(stamp_ns=pose[0],mode=name,cells=len(cells),
                black=sum(v==100 for v in values),unknown=sum(v<0 for v in values),free=sum(v==0 for v in values)))

    with (out/'clear_events.jsonl').open('w') as stream:
        for _,_,record in messages(args.bag,[p['depth_topic']]):
            image=deserialize_message(record.data,Image);stamp=stamp_ns(image)
            if stamp not in frames:continue
            while cursor<len(path) and path[cursor][0]<=stamp:emit(path[cursor]);cursor+=1
            frame=frames[stamp];b=frame['base_to_map'];pose=pose_for_footprint(stamp,b['translation']+b['quaternion'])
            points=sampled_points(image,*frame['intrinsics'],cfg['pixel_stride'],cfg['min_depth'],cfg['max_depth'])
            points=transform_points(points,recorded_transform(frame['camera_to_map']))
            for model in models.values():
                model.update(points,frame['camera_to_map']['translation'],b['translation'],stamp,pose[-1],
                    p['hazard_slope_limit_deg'],p['hazard_roughness_limit'],p['hazard_step_limit'])
            a,z=models.values()
            # 解除条件以外の危険検出と、terrain channelは全画像で一致すべき。
            if a.danger_keys!=z.danger_keys:raise ValueError('危険検出が条件間で不一致')
            if a.cells.keys()!=z.cells.keys():raise ValueError('保持対象セルが不一致')
            if any(a.cells[k]['terrain']!=z.cells[k]['terrain'] for k in a.cells):
                raise ValueError('terrain判定が変化しました')
            total['danger_cell_observations']+=len(a.danger_keys)
            for key in list(pending):
                if key not in z.cells:total['extra_clear_left_window']+=1;del pending[key]
                elif key in z.danger_keys:
                    if z.cells[key]['obstacle']!=100:raise ValueError('再観測した危険を即時反映できません')
                    event=pending.pop(key)
                    reappearances.append(dict(**event,reappearance_stamp_ns=stamp,
                        elapsed_sec=(stamp-event['stamp_ns'])*1e-9))
            # 緩和で受理可能になる観測候補を現行側のactiveセルで集計する。
            for check in a.checks.values():
                if check['plane'] and not check['strict']:
                    total['baseline_low_candidates_blocked_only_by_features']+=1
                    if check['slope_valid'] and check['roughness_valid'] and not check['step_valid']:
                        total['baseline_low_candidates_blocked_only_by_step']+=1
            diff=Counter()
            for key in a.cells:
                av,bv=a.cells[key]['obstacle'],z.cells[key]['obstacle']
                if av!=bv:diff[f'{av}_to_{bv}']+=1
                if av==100 and bv!=100:unique_added.add(key)
            diff_rows.append(dict(stamp_ns=stamp,baseline_black_to_free=diff['100_to_0'],
                baseline_black_to_unknown=diff['100_to_-1'],baseline_unknown_to_free=diff['-1_to_0'],
                baseline_free_to_unknown=diff['0_to_-1'],baseline_not_black_to_black=diff['0_to_100']+diff['-1_to_100']))
            for name,model in models.items():
                for event in model.events:
                    extra=(name=='plane_only' and event['to']==0 and a.cells[(event['cell_x'],event['cell_y'])]['obstacle']!=0)
                    stats[name]['clears_to_free' if event['to']==0 else 'clears_to_unknown']+=1
                    if extra:
                        total['extra_clear_to_free_events']+=1
                        baseline_value=a.cells[(event['cell_x'],event['cell_y'])]['obstacle']
                        total[f'extra_clear_baseline_{baseline_value}']+=1
                        valid_hist[event['valid_count']]+=1
                        current=event['current_support']
                        total['extra_clear_current_step_missing' if current and not current['strict'] else
                              'extra_clear_history_effect']+=1
                        pending[(event['cell_x'],event['cell_y'])]=event
                    stream.write(json.dumps(dict(mode=name,extra=extra,**event),allow_nan=False)+'\n')
                if stamp in selected:rows.append(dict(stamp_ns=stamp,mode=name,**coverage(model,pose)))
            seen.append(stamp)
            if len(seen)%200==0:print('frames',len(seen),flush=True)
    while cursor<len(path):emit(path[cursor]);cursor+=1
    if seen!=list(frames):raise ValueError('採用画像列がtraceと不一致')
    if len(selected)!=len(snapshots) or len(rows)!=2*len(snapshots):raise ValueError('snapshot件数が不整合')
    results={}
    for name in models:
        chosen=[r for r in rows if r['mode']==name];foot=[r for r in footprints if r['mode']==name]
        results[name]={'distances':{}}
        for d in BANDS:
            n=sum(r[f'd{d}_cells'] for r in chosen)
            results[name]['distances'][str(d)]={cue:100*sum(r[f'd{d}_{cue}'] for r in chosen)/n for cue in ('free','unknown','black')}
        n=sum(r['cells'] for r in foot)
        results[name]['footprint']=dict(samples=len(foot),black_footprint_percent=100*np.mean([r['black']>0 for r in foot]),
            black_cell_percent=100*sum(r['black'] for r in foot)/n,unknown_cell_percent=100*sum(r['unknown'] for r in foot)/n,
            fully_known_percent=100*np.mean([r['unknown']==0 for r in foot]))
        results[name]['events']=dict(stats[name])
    summary=dict(frames=len(seen),snapshots_per_case=len(snapshots),results=results,settings=cfg,
        diagnostics=dict(total,unique_cells_with_baseline_black_removed=len(unique_added),
            extra_clear_valid_observations_histogram=dict(valid_hist),reappeared_after_extra_clear=len(reappearances),
            pending_extra_clears_at_end=len(pending)),footprint_width_m=.45,footprint_length_m=.55,path_sample_spacing_m=.25,
        checks=dict(danger_equal_every_frame=True,terrain_equal_every_frame=True,retained_cells_equal_every_frame=True),
        trace_sha256=hashlib.sha256(Path(args.trace).read_bytes()).hexdigest(),
        model_sha256=hashlib.sha256(Path(inspect.getfile(IndependentObstacles)).read_bytes()).hexdigest())
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    (out/'reappearances.json').write_text(json.dumps(reappearances,ensure_ascii=False,indent=2))
    write_csv(out/'snapshots.csv',rows);write_csv(out/'footprints.csv',footprints);write_csv(out/'differences.csv',diff_rows)
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
