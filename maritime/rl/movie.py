"""Render a fixed-checkpoint, paired 2D learning replay from Python trajectories."""
import argparse
import hashlib
import json
from math import sin,cos
from pathlib import Path
import subprocess

STEPS=(0,32768,98304,196608,327680,458752,602112)
W,H,FPS=1280,720,12
BG='#0b2430';PANEL='#12333f';GRID='#214450';TEXT='#e5f2f4';MUTED='#9eb9c3'
TEAL='#64dfca';AMBER='#ffbe83';RED='#ff5555';GREEN='#4aef89'


def render_frame(pair,steps,index,total,time,views,version="v5"):
    from PIL import Image,ImageDraw,ImageFont
    image=Image.new('RGB',(W,H),BG);draw=ImageDraw.Draw(image)
    def font(size):return ImageFont.load_default(size=size)
    draw.text((30,20),f'{version.upper()} · REINFORCEMENT LEARNING FOR MARITIME NAVIGATION',fill=MUTED,font=font(19))
    draw.text((30,52),f'N = {steps:,} training steps',fill=TEXT,font=font(34))
    draw.text((30,96),'Same head-on encounter · deterministic checkpoints · 30x simulation playback',fill=MUTED,font=font(18))
    for col,result in enumerate(pair):
        left=24+col*632
        panel=Image.new('RGB',(608,508),PANEL);d=ImageDraw.Draw(panel)
        d.text((18,14),'RAW POLICY' if col==0 else 'WITH SAFETY FILTER',fill=TEXT,font=font(22))
        tick=min(int(time),len(result['trace']))
        frame=result['trace'][tick-1] if tick else dict(own=result['initial'],targets=result['initial_targets'],clearance_m=None)
        ended=time>=result['elapsed_s'];collision=ended and result['collision'];arrival=ended and result['reached']
        gap=frame['clearance_m'];color=RED if collision else GREEN if arrival else '#ffc04d' if gap is not None and gap<20 else TEAL
        status='COLLISION' if collision else 'GOAL REACHED' if arrival else 'TIMED OUT' if ended else 'MARGIN BREACH' if gap is not None and gap<20 else 'NAVIGATING'
        d.text((18,48),status,fill=color,font=font(17))
        minx,maxx,miny,maxy=views
        scale=min(560/(maxx-minx),350/(maxy-miny))
        def xy(v):return (304+(v['x']-(minx+maxx)/2)*scale,260-(v['y']-(miny+maxy)/2)*scale)
        for x in range(20,600,40):d.line((x,84,x,442),fill=GRID)
        for y in range(84,443,40):d.line((20,y,588,y),fill=GRID)
        d.text((22,88),'N',font=font(15),fill=MUTED)
        d.line((42,108,42,88),fill=MUTED,width=2);d.line((38,94,42,88,46,94),fill=MUTED,width=2)
        d.line((*xy(result['initial']),*xy(result['goal'])),fill='#4b6b79',width=1)
        for p in result['polygons']:d.polygon([xy(dict(x=x,y=y)) for x,y in p],fill='#6c4a43',outline=AMBER)
        ownpath=[xy(result['initial']),*[xy(f['own']) for f in result['trace'][:tick]]]
        if len(ownpath)>1:d.line(ownpath,fill=TEAL,width=2)
        for target in range(len(result['initial_targets'])):
            path=[xy(result['initial_targets'][target]),*[xy(f['targets'][target]) for f in result['trace'][:tick]]]
            if len(path)>1:d.line(path,fill='#a77755',width=1)
        def boat(v,fill):
            x,y=xy(v);a=v['heading']
            shape=[(0,-12),(6,-5),(6,10),(-6,10),(-6,-5)]
            d.polygon([(x+u*cos(a)-w*sin(a),y+u*sin(a)+w*cos(a)) for u,w in shape],fill=fill)
            d.polygon([(x+u*cos(a)-w*sin(a),y+u*sin(a)+w*cos(a)) for u,w in [(-3,-1),(3,-1),(3,6),(-3,6)]],fill=BG)
            radius=max(2,v['radius']*scale)
            d.ellipse((x-radius,y-radius,x+radius,y+radius),outline=fill,width=1)
        own=frame['own'];x,y=xy(own);radius=(own['radius']+20)*scale
        d.ellipse((x-radius,y-radius,x+radius,y+radius),outline=color,width=1)
        boat(own,color)
        for target in frame['targets']:boat(target,AMBER)
        gx,gy=xy(result['goal']);d.ellipse((gx-5,gy-5,gx+5,gy+5),outline=TEXT,width=2);d.text((gx+9,gy-9),'GOAL',fill=TEXT,font=font(14))
        if collision:d.text((x+14,y-20),'X',fill=RED,font=font(28))
        if arrival:d.line((x+14,y-10,x+20,y-4,x+31,y-18),fill=GREEN,width=3)
        d.rectangle((0,448,608,508),fill=PANEL)
        d.text((18,456),f't = {tick:3d} s    speed = {own["speed"]:.2f} m/s',fill=TEXT,font=font(17))
        label='--' if gap is None else f'{gap:.1f} m'
        d.text((18,482),f'Hull clearance: {label}    margin: 20 m',fill=MUTED,font=font(15))
        image.paste(panel,(left,132))
    draw.text((30,657),f'Checkpoint {index+1}/{total} · intervening training steps are skipped',fill=MUTED,font=font(17))
    draw.text((30,685),'Perfect object states · reduced 2D dynamics · no claim of COLREG certification',fill=MUTED,font=font(16))
    draw.rounded_rectangle((1030,665,1250,674),radius=4,fill=GRID)
    draw.rounded_rectangle((1030,665,1030+220*(index+1)/total,674),radius=4,fill=TEAL)
    return image


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    from stable_baselines3 import PPO
    from ..benchmark import scenario_config
    version=json.loads((args.run/"training.json").read_text())["version"]
    if version=="v7":
        from ..v7.replay import rollout
    elif version=="v6":
        from ..v6.evaluate import rollout
    elif version=="v5":
        from ..v5.evaluate import rollout
    else:parser.error("Movie exporter supports V5, V6 and V7")
    import torch
    torch.set_num_threads(1)
    output=args.output;output.mkdir(parents=True,exist_ok=True)
    if (output/'learning.mp4').exists():parser.error('Movie already exists; choose a fresh output directory')
    paths=[args.run/f'checkpoint-{steps}.zip' for steps in STEPS]
    for path in paths:
        if not path.exists():parser.error(f'Missing checkpoint: {path.name}')
    config=scenario_config('head_on');runs=[];metadata=[]
    for steps,path in zip(STEPS,paths):
        policy=PPO.load(path,device='cpu')
        if policy.num_timesteps!=steps:raise ValueError(f'Checkpoint step counter mismatch: {path.name}')
        pair=[rollout(policy,config,shield,'head_on') for shield in (False,True)]
        runs.append(pair)
        metadata.append(dict(steps=steps,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),outcomes=[{k:r[k] for k in ('reached','collision','timeout','elapsed_s','minimum_clearance_m','safety_filter')} for r in pair]))
        print('Rendered trajectories:',steps,flush=True)
    # One viewport shared by every checkpoint and filter setting. No auto-framing
    # that could conceal detours or make one policy appear closer to the goal.
    points=[config['own'],config['goal'],config['target']]+[f['own'] for pair in runs for r in pair for f in r['trace']]
    views=(min(p['x'] for p in points)-50,max(p['x'] for p in points)+50,min(p['y'] for p in points)-50,max(p['y'] for p in points)+50)
    command=['ffmpeg','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','23','-pix_fmt','yuv420p','-movflags','+faststart','-map_metadata','-1',str(output/'learning.mp4')]
    process=subprocess.Popen(command,stdin=subprocess.PIPE)
    try:
        for index,(steps,pair) in enumerate(zip(STEPS,runs)):
            duration=max(r['elapsed_s'] for r in pair)
            for frame in range(int(duration/30*FPS)+2*FPS):
                time=min(duration,frame/FPS*30)
                image=render_frame(pair,steps,index,len(STEPS),time,views,version)
                if index==len(STEPS)-1 and frame==0:image.save(output/'learning-poster.png')
                process.stdin.write(image.tobytes())
        process.stdin.close()
        if process.wait()!=0:raise RuntimeError('FFmpeg failed')
    except BaseException:
        process.kill();process.wait();raise
    subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-i',str(output/'learning.mp4'),'-filter_complex','[0:v]fps=6,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer','-loop','0',str(output/'learning-preview.gif')],check=True)
    from ..recording import engine_fingerprint
    source=hashlib.sha256(engine_fingerprint().encode())
    for path in [Path(__file__).with_name('env.py'),*sorted((Path(__file__).parent.parent/'v5').glob('*.py'))]:source.update(path.read_bytes())
    if version in ('v6','v7'):
        for path in sorted((Path(__file__).parent.parent/'v6').glob('*.py')):source.update(path.read_bytes())
    if version=='v7':
        for path in sorted((Path(__file__).parent.parent/'v7').glob('*.py')):source.update(path.read_bytes())
    (output/'movie.json').write_text(json.dumps(dict(version=version,source_sha256=source.hexdigest(),scenario=config,checkpoint_selection='Fixed step schedule, no outcome-based selection',frames_per_second=FPS,simulation_speed=30,viewport=views,checkpoints=metadata),indent=2,allow_nan=False)+'\n')
    print('Saved video, GIF preview, poster and provenance manifest',flush=True)


if __name__=='__main__':main()
