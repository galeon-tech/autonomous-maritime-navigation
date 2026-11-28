from dataclasses import asdict
from math import pi, hypot, radians
from time import perf_counter
from .core import Vessel, step, advance, swept_clearance, polygon_clearance, wrap, Model
from .planner import Planner


def scenarios():
    return {
        'head_on': (Vessel(0,0,0), Vessel(0,300,pi), Vessel(0,600,0), []),
        'crossing_give_way': (Vessel(0,0,0), Vessel(150,150,-pi/2), Vessel(0,600,0), []),
        'crossing_stand_on': (Vessel(0,0,0), Vessel(-150,150,pi/2), Vessel(0,600,0), []),
        'overtaking': (Vessel(0,0,0), Vessel(0,100,0,1.5), Vessel(0,600,0), []),
        'being_overtaken': (Vessel(0,0,0), Vessel(0,-100,0,4), Vessel(0,600,0), []),
        'static_obstacle': (Vessel(0,0,0), Vessel(0,150,0,0, radius=8), Vessel(0,600,0), []),
        'exclusion': (Vessel(0,0,0), Vessel(1000,1000,0,0), Vessel(0,600,0),
                      [[(-15,130),(15,130),(15,170),(-15,170)]]),
        'clear': (Vessel(0,0,0), Vessel(1000,1000,0,0), Vessel(0,600,0), []),
    }


def evaluate(trace, initial, encounter):
    """Checks physical trajectories, not planner role labels. Scoped proxies only."""
    headings = [wrap(row['own']['heading']-initial.heading) for row in trace]
    result = {}
    if encounter in ('head_on','crossing_give_way'):
        result['substantial_starboard_turn'] = max(headings, default=0) >= radians(15)
        result['no_initial_port_turn'] = next((h >= 0 for h in headings if abs(h)>radians(2)), True)
    if encounter == 'crossing_give_way':
        # At ownship crossing target's east-west track, it must be astern (east).
        crossings = [r for r in trace if r['own']['y'] >= 150]
        result['passes_astern'] = bool(crossings) and crossings[0]['own']['x'] > crossings[0]['target']['x']
    if encounter in ('crossing_stand_on','being_overtaken'):
        early = [r for r in trace if r['time'] <= 10]
        result['initial_course_speed_held'] = all(abs(wrap(r['own']['heading']-initial.heading)) < radians(2)
                                               and abs(r['own']['speed']-initial.speed)<0.1 for r in early)
    return result


def run(name, mode='sampling', limit=300, margin=20, variant=0, config=None, model=Model(), cruise_speed=3.0, horizon=80):
    own,target,goal,polygons = scenarios()[name] if config is None else (
        Vessel(**config['own']), Vessel(**config['target']), Vessel(**config['goal']), config.get('polygons',[]))
    # Deterministic speed variation; scenario geometry remains fixed.
    if variant:
        from dataclasses import replace
        target = replace(target, speed=max(0,target.speed+variant))
    initial = own
    initial_target = target
    planner = Planner(margin=margin,mode=mode,model=model,cruise_speed=cruise_speed,horizon=horizon)
    trace, runtimes = [], []
    minimum, path, fallbacks = float('inf'),0.0,0
    reached = False
    for tick in range(limit):
        if tick % 2 == 0:
            start = perf_counter()
            course,speed,role,infeasible = planner.plan(own,target,goal,polygons)
            runtimes.append(perf_counter()-start)
            fallbacks += int(infeasible)
        nxt,onxt = step(own,course,speed,1,model),advance(target,1)
        clearance = swept_clearance(own,nxt,target,onxt)
        if polygons:
            clearance = min(clearance, *(polygon_clearance(own,nxt,p) for p in polygons))
        minimum = min(minimum,clearance)
        path += hypot(nxt.x-own.x,nxt.y-own.y)
        own,target = nxt,onxt
        trace.append(dict(time=tick+1,own=asdict(own),target=asdict(target),
                          course=course,speed=speed,role=role,infeasible=infeasible,clearance_m=clearance))
        if clearance <= 0:
            break
        if hypot(own.x-goal.x,own.y-goal.y)<10:
            reached=True
            break
    ordered = sorted(runtimes)
    return dict(scenario=name,planner=mode,variant=variant,reached=reached,
                initial=asdict(initial),initial_target=asdict(initial_target),goal=asdict(goal),
                polygons=polygons,margin_m=margin,model=asdict(model),cruise_speed=cruise_speed,horizon=horizon,
                collision=minimum<=0,minimum_clearance_m=minimum,margin_violation=minimum<margin,
                elapsed_s=len(trace),path_m=path,infeasible_replans=fallbacks,
                timeout=not reached and minimum>0,
                steering_travel_rad=sum(abs(b['own']['steering']-a['own']['steering']) for a,b in zip(trace,trace[1:])),
                route_overhead_m=path-hypot(goal.x-initial.x,goal.y-initial.y),
                runtime_p95_ms=1000*ordered[min(len(ordered)-1,int(.95*len(ordered)))],
                rule_checks=evaluate(trace,initial,name),trace=trace)
