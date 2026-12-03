"""Render a real-time-scale MuJoCo replay of B on the reconstructed track."""

from argparse import ArgumentParser
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import cv2
import mujoco
import numpy as np

from screen_home_lap import models_for
from simulate_reconstructed_track import evaluate, route


FPS = 24
WIDTH = 960
HEIGHT = 640


class Recording:
    def __init__(self):
        self.poses = []
        self.decisions = []

    def bind(self, trial):
        env = trial.env
        advance, step, move = env._advance, trial.step, trial.move
        self.poses.append((trial.elapsed, env.data.qpos.copy()))
        command_time = trial.elapsed

        def capture(target, duration):
            advance(target, duration)
            self.poses.append((trial.elapsed, env.data.qpos.copy()))

        def decision(time_limit, adjustment):
            nonlocal command_time
            command_time = trial.elapsed
            before = trial.events.copy()
            step(time_limit, adjustment)
            current = trial.events - before
            if current["corner"]:
                state = "PIVOT"
            elif any(key in current for key in ("backtrack","search_pivot","search_arc")):
                state = "RECOVERY"
            else:
                state = "FOLLOW"
            right,left = trial.decision_ir[-1]
            self.decisions.append((command_time, left, right, state,
                                   min(1,trial.max_progress/trial.track.length)))

        def record_command(*args, **kwargs):
            nonlocal command_time
            command_time = trial.elapsed
            return move(*args, **kwargs)

        env._advance = capture
        trial.step = decision
        trial.move = record_command


def visual_model(source, course, width):
    root = ET.parse(source).getroot()
    world = root.find("worldbody")
    world.remove(world.find("geom[@name='track']"))
    for index,(start,end) in enumerate(zip(course[:-1],course[1:])):
        x,y=(start+end)/2
        edge=end-start
        length=np.linalg.norm(edge)
        yaw=np.arctan2(edge[1],edge[0])
        ET.SubElement(world,"geom",name=f"tape_{index}",type="box",contype="0",conaffinity="0",
                      size=f"{length/2+.001} {width/2} .0004",pos=f"{x} {y} .0002",
                      euler=f"0 0 {yaw}",rgba=".025 .029 .035 1")
    x,y=course[0]
    ET.SubElement(world,"geom",name="lap_start",type="cylinder",size=".012 .0006",
                  pos=f"{x} {y+.055} .00055",rgba=".95 .47 .12 1",contype="0",conaffinity="0")
    model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    model.vis.global_.offwidth=WIDTH
    model.vis.global_.offheight=HEIGHT
    return model


def hud(frame, when, values, length, speed, finished):
    _,left,right,state,progress=values
    frame[:91]=[239,235,226]
    frame[-66:]=[34,26,19]
    color=(39,32,25)
    font=cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(frame,"CM-530 / RECONSTRUCTED LAB TRACK",(25,33),font,.76,color,2,cv2.LINE_AA)
    cv2.putText(frame,f"B low HOME  |  stride 32  |  IR 22 mm  |  tape {length*1000:.1f} mm",
                (26,65),font,.56,color,1,cv2.LINE_AA)
    text=f"{when:05.1f} s sim  /  {speed:g}x playback"
    cv2.putText(frame,text,(660,35),font,.59,color,1,cv2.LINE_AA)
    state="FINISHED" if finished else state
    cv2.putText(frame,state,(26,HEIGHT-27),font,.7,(203,235,245),2,cv2.LINE_AA)
    for x,value,label,fill in ((238,left,"LEFT / IV",(157,194,47)),(515,right,"RIGHT / I",(54,152,238))):
        cv2.putText(frame,f"{label}  {value}%",(x,HEIGHT-38),font,.48,(239,239,239),1,cv2.LINE_AA)
        cv2.rectangle(frame,(x,HEIGHT-24),(x+205,HEIGHT-15),(83,71,58),-1)
        cv2.rectangle(frame,(x,HEIGHT-24),(x+round(205*value/100),HEIGHT-15),fill,-1)
    cv2.putText(frame,f"LAP {100*progress:5.1f}%",(782,HEIGHT-27),font,.55,(239,239,239),1,cv2.LINE_AA)


def render(path, model, course, recording, width, speed, finished):
    data=mujoco.MjData(model)
    camera=mujoco.MjvCamera()
    camera.lookat[:]=(*((course.min(axis=0)+course.max(axis=0))/2),.01)
    camera.distance=1.48
    camera.azimuth=112
    camera.elevation=-63
    times=np.array([row[0] for row in recording.poses])
    poses=np.array([row[1] for row in recording.poses])
    decisions=np.array([row[0] for row in recording.decisions])
    clock=np.arange(0,times[-1]+speed*1.5,speed/FPS)
    normal=np.asarray([np.interp(np.minimum(clock,times[-1]),times,column) for column in poses.T]).T
    normal[:,3:7]/=np.linalg.norm(normal[:,3:7],axis=1,keepdims=True)
    ffmpeg=["ffmpeg","-y","-v","error","-f","rawvideo","-pix_fmt","bgr24",
            "-s",f"{WIDTH}x{HEIGHT}","-r",str(FPS),"-i","-","-an","-c:v","libx264",
            "-pix_fmt","yuv420p","-crf","22","-movflags","+faststart",str(path)]
    with subprocess.Popen(ffmpeg,stdin=subprocess.PIPE) as encoder, mujoco.Renderer(model,height=HEIGHT,width=WIDTH) as renderer:
        for when,qpos in zip(clock,normal):
            data.qpos[:]=qpos
            mujoco.mj_forward(model,data)
            renderer.update_scene(data,camera=camera)
            frame=cv2.cvtColor(renderer.render(),cv2.COLOR_RGB2BGR)
            index=max(0,int(np.searchsorted(decisions,when,side="right"))-1)
            hud(frame,min(when,times[-1]),recording.decisions[index],width,speed,finished and when>=times[-1])
            encoder.stdin.write(frame.tobytes())
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("FFmpeg failed to encode the replay")
    return float(times[-1])


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("--source",required=True,type=Path)
    parser.add_argument("--geometry",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--speed",default=3.0,type=float)
    parser.add_argument("--seed",default=1402,type=int)
    args=parser.parse_args()
    if args.speed<=0:
        parser.error("speed must be positive")
    args.output.mkdir(parents=True)
    info=json.loads(args.geometry.read_text())
    points=np.asarray(info["centerline_xy_m"])*[1,-1]
    course=route(points,False)
    model_folder=models_for(args.source/"models",args.output/"home-b", -12,22)
    actor=json.loads((args.source/"residual-43/actor.json").read_text())
    layers=[(np.asarray(x["weight"],np.float32),np.asarray(x["bias"],np.float32)) for x in actor["layers"]]
    recording=Recording()
    result=evaluate(("b",22,"physical","nominal",args.seed,False),
                    models={("b",22):model_folder},points=points,layers=layers,
                    tape_width=info["tape_width_mm"]/1000,recorder=recording.bind)
    width=info["tape_width_mm"]/1000
    model=visual_model(model_folder/"nominal.xml",course,width)
    seconds=render(args.output/"b-track-replay.mp4",model,course,recording,width,args.speed,
                   result["outcome"]=="finished")
    print(f'{result["outcome"]}: {seconds:.2f} simulated seconds and {result["half_steps"]} half-steps')


if __name__=="__main__":
    main()
