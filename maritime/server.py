"""Local UI/API server. Run: python3 -m maritime.server (after web build)."""
import argparse
import json
import math
from dataclasses import asdict
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.parse import urlparse
from .benchmark import run, scenarios
from .core import Model, Vessel, step

MODEL_BOUNDS = dict(max_speed=(.5,12), acceleration=(.02,2), deceleration=(.02,2),
                    max_steering=(.05,1), steering_rate=(.01,.5), yaw_gain=(.005,.2), yaw_time=(1,10))


def number(value, low, high):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not low<=value<=high:
        raise ValueError(f'Expected a finite number between {low} and {high}')
    return value


def templates():
    return {name:dict(own=asdict(a),target=asdict(b),goal=asdict(g),polygons=p)
            for name,(a,b,g,p) in scenarios().items()}


def simulate(body):
    if not isinstance(body,dict): raise ValueError('Expected an object')
    name=body.get('scenario')
    if name not in scenarios(): raise ValueError('Unknown scenario')
    mode=body.get('planner','sampling')
    if mode not in ('sampling','cpa','waypoint'): raise ValueError('Unknown planner')
    original=templates()[name]
    config=json.loads(json.dumps(original))
    overrides=body.get('vessels',{})
    if not isinstance(overrides,dict) or set(overrides)-{'own','target','goal'}: raise ValueError('Unknown vessel')
    for who,fields in overrides.items():
        if not isinstance(fields,dict) or set(fields)-{'x','y','heading','speed','radius'}: raise ValueError('Unknown vessel parameter')
        for key,value in fields.items():
            bounds={'x':(-2000,2000),'y':(-2000,2000),'heading':(-math.pi*2,math.pi*2),'speed':(0,12),'radius':(.5,30)}[key]
            config[who][key]=number(value,*bounds)
    settings=asdict(Model())
    supplied=body.get('model',{})
    if not isinstance(supplied,dict) or set(supplied)-set(MODEL_BOUNDS): raise ValueError('Unknown model parameter')
    for key,value in supplied.items(): settings[key]=number(value,*MODEL_BOUNDS[key])
    model=Model(**settings)
    cruise=number(body.get('cruise_speed',3),.1,model.max_speed)
    if config['own']['speed']>model.max_speed: raise ValueError('Initial own speed exceeds maximum speed')
    margin=number(body.get('margin',20),0,100)
    result=run(name,mode,config=config,model=model,cruise_speed=cruise,margin=margin)
    # Canonical monitors encode fixed geometry and timing: do not apply to edited runs.
    canonical=(not name.startswith("multi_") and config==original and model==Model() and cruise==3 and margin==20)
    result['monitor_scope']='Canonical scenario checks' if canonical else 'Not evaluated: multi-vessel or edited configuration'
    if not canonical: result['rule_checks']={}
    # Python projections use precisely the model used for simulation/prediction.
    for row in result['trace']:
        state=Vessel(**row['own'])
        row['projection']=[[state.x,state.y]]
        for t in range(40):
            state=step(state,row['course'],row['speed'],1,model)
            if t%4==3: row['projection'].append([state.x,state.y])
    return result


LOCK=Lock()
class Handler(SimpleHTTPRequestHandler):
    def reply(self,status,data):
        encoded=json.dumps(data,allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(encoded)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(encoded)

    def do_GET(self):
        if self.path=='/api/templates':
            return self.reply(200,dict(scenarios=templates(),model=asdict(Model())))
        if self.path.startswith('/api/'): return self.reply(404,{'error':'Unknown endpoint'})
        return super().do_GET()

    def do_POST(self):
        if self.path!='/api/run': return self.reply(404,{'error':'Unknown endpoint'})
        origin=self.headers.get('Origin')
        if origin and origin not in (f'http://{self.headers.get("Host")}', 'http://127.0.0.1:5173','http://localhost:5173'):
            return self.reply(403,{'error':'Origin not allowed'})
        if self.headers.get('Content-Type','').split(';')[0]!='application/json':
            return self.reply(415,{'error':'Use application/json'})
        try:
            length=int(self.headers.get('Content-Length','0'))
            if not 0<length<=16384: raise ValueError('Invalid request size')
            body=json.loads(self.rfile.read(length))
        except (ValueError,UnicodeDecodeError): return self.reply(400,{'error':'Invalid JSON request'})
        if not LOCK.acquire(blocking=False): return self.reply(429,{'error':'A simulation is already running'})
        try:
            self.reply(200,simulate(body))
        except (ValueError,TypeError,KeyError) as error:
            self.reply(400,{'error':str(error)})
        finally: LOCK.release()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=4324)
    args=parser.parse_args()
    root=Path(__file__).resolve().parent.parent/'web'/'dist'
    if not root.is_dir(): parser.error('Build the UI first: cd web && npm install && npm run build')
    server=ThreadingHTTPServer(('127.0.0.1',args.port),lambda *a,**kw:Handler(*a,directory=str(root),**kw))
    print(f'Maritime Navigation Lab: http://127.0.0.1:{args.port}',flush=True)
    server.serve_forever()


if __name__=='__main__': main()
