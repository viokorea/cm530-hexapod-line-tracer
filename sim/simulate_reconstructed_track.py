"""Replay B on the AprilTag-rectified lab course and compare IR distributions."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
from itertools import product
import json
from pathlib import Path
import re

import numpy as np

from frozen_ppo import FieldTrial, ResidualEnv
from physics_study import dump
from screen_home_lap import models_for
from track import Track
from train import Gait


class FieldTrackTrial(FieldTrial):
    def __init__(self, *args, tape_width, **kwargs):
        super().__init__(*args, **kwargs)
        self.tape_half_width=tape_width/2
        self.decision_ir=[]
        self.trace=[]
        self.corner_yaw_deg=[]

    def step(self, time_limit, adjustment=(0,0,1)):
        left,right=self.observe()
        self.decision_ir.append((int(right),int(left)))
        before=self.events['corner']
        rotation=self.env.data.xmat[self.chassis_id]
        yaw=np.arctan2(rotation[3],rotation[0])
        super().step(time_limit,adjustment)
        if self.events['corner']>before:
            change=np.arctan2(rotation[3],rotation[0])-yaw
            self.corner_yaw_deg.append(float(np.degrees(np.arctan2(np.sin(change),np.cos(change)))))

    def record_motion(self, time_limit):
        super().record_motion(time_limit)
        self.trace.append(self.position.tolist())


def route(points, reverse):
    if reverse:
        points=points[::-1]
    difference=points[1]-points[0]
    angle=np.arctan2(difference[1],difference[0])
    rotate=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    return (points-points[0])@rotate


def ir_stats(rows):
    values=np.asarray(rows)
    d=values[:,0]-values[:,1]
    return {"n":len(values), "median_i_iv":np.median(values,axis=0).tolist(),
            "both_below_13_pct":float(np.mean(values.max(axis=1)<13)*100),
            "both_above_70_pct":float(np.mean(values.min(axis=1)>=70)*100),
            "left_stronger_pct":float(np.mean(d< -14)*100),
            "right_stronger_pct":float(np.mean(d>14)*100)}


def evaluate(option, *, models, points, layers, tape_width, recorder=None, stride=32,
             correction_limit=18, corner_ticks=56, follow_timing=None, keep_trace=True):
    profile,spacing,width_kind,condition,seed,reverse=option
    calibration=((309,323),(180,217)) if profile=="b" else ((308,329),(167,219))
    floor=Track(route(points,reverse))
    width=tape_width if width_kind=="physical" else .035

    def factory(_track,gait,physics_seed,*,cpg):
        trial=FieldTrackTrial(floor,gait,physics_seed,models=models[(profile,spacing)],
                              condition=condition,cpg=cpg,tape_width=width)
        trial.white,trial.dark=map(np.asarray,calibration)
        trial.controller.correction_limit = correction_limit
        trial.controller.corner_ticks = corner_ticks
        if follow_timing is not None:
            lift, land, settle = follow_timing
            trial.follow_gait = replace(gait, lift_wait=lift/1000, land_wait=land/1000, sweep_settle=settle/1000)
        return trial

    def predict(value):
        for weight,bias in layers[:-1]:
            value=np.maximum(weight@value+bias,0)
        weight,bias=layers[-1]
        return np.clip(weight@value+bias,-1,1)

    env=ResidualEnv(factory)
    env.gait=Gait(stride=stride)
    env.time_limit=150
    obs,_=env.reset(options={"case":("straight",seed,False)})
    try:
        if recorder is not None:
            recorder(env.trial)
        while env.trial.outcome is None:
            obs,*_=env.step(predict(obs))
        trial=env.trial
        result = {"profile":profile,"spacing_mm":spacing,"tape":width_kind,"tape_width_mm":width*1000,
                "condition":condition,"seed":seed,"reverse":reverse,"ir":ir_stats(trial.decision_ir),
                "corner_yaw_deg":trial.corner_yaw_deg, **trial.result()}
        if keep_trace:
            result.update(ir_samples_i_iv=trial.decision_ir, path=trial.trace)
        return result
    finally:
        env.close()


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("--source",required=True,type=Path)
    parser.add_argument("--geometry",required=True,type=Path)
    parser.add_argument("--lap-log",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    args=parser.parse_args()
    out=args.output
    out.mkdir(parents=True,exist_ok=False)
    geometry=json.loads(args.geometry.read_text())
    points=np.asarray(geometry["centerline_xy_m"])*[1,-1]
    models={(profile,spacing):models_for(args.source/"models",out/f"{profile}-{spacing}",home,spacing)
            for (profile,home),spacing in product((("b",-12),("reference",0)),(22,29))}
    actor=json.loads((args.source/"residual-43/actor.json").read_text())
    layers=[(np.asarray(x["weight"],np.float32),np.asarray(x["bias"],np.float32)) for x in actor["layers"]]
    cases=list(product(("b","reference"),(22,29),("physical","effective35"),
                       ("nominal","pad","rf-noise"),(1401,1402),(False,True)))
    job=partial(evaluate,models=models,points=points,layers=layers,tape_width=geometry["tape_width_mm"]/1000)
    with ProcessPoolExecutor(max_workers=10) as pool:
        rows=list(pool.map(job,cases))
    lap=args.lap_log.read_text(errors="replace").rsplit("IR calibration applied",1)[-1]
    readings=[tuple(map(int,r)) for r in re.findall(r"dark% I/IV=(\d+)/(\d+)",lap)]
    dump(out/"simulation.json",{"real_lap_ir":ir_stats(readings),"runs":rows})


if __name__=="__main__":
    main()
