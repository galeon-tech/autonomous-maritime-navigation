"""Encounter-state policy and dynamics-constrained receding-horizon search."""
from math import radians, hypot, pi
from .core import bearing, wrap, cpa, step, advance, swept_clearance, polygon_clearance, Model


def classify(own, target):
    relative = wrap(bearing(own,target)-own.heading)
    other_view = abs(wrap(bearing(target,own)-target.heading))
    if other_view > radians(112.5) and own.speed > target.speed:
        return 'overtaking'
    if abs(relative) > radians(112.5) and target.speed > own.speed:
        return 'overtaken'
    if abs(relative) < radians(15) and abs(abs(wrap(target.heading-own.heading))-pi) < radians(20):
        return 'head_on'
    return 'give_way' if 0 < relative < radians(112.5) else 'stand_on'


class Planner:
    def __init__(self, margin=20.0, horizon=80, mode='sampling', model=Model(), cruise_speed=3.0):
        self.model = model
        self.cruise_speed = min(cruise_speed, model.max_speed)
        self.margin, self.horizon, self.mode = margin, horizon, mode
        self.role = None
        self.original_heading = None
        self.original_speed = None
        self.previous_course = None
        self.elapsed = 0

    def plan(self, own, target, goal, polygons=(), others=()):
        route = bearing(own, goal)
        t, d = cpa(own,target)
        distance = hypot(target.x-own.x, target.y-own.y)
        risk = t < 2 * self.horizon and d < self.margin+own.radius+target.radius
        if self.mode == 'waypoint':
            return route, self.cruise_speed, 'waypoint', False
        if self.role is None and risk:
            self.role = classify(own,target)
            self.original_heading, self.original_speed = own.heading, own.speed
        # Persist responsibilities until the other vessel is behind and opening.
        opening = sum((b-a)* (vb-va) for a,b,va,vb in zip(
            (own.x,own.y),(target.x,target.y),own.velocity,target.velocity)) > 0
        if self.role and opening and distance > self.margin+own.radius+target.radius+40:
            self.role = None
        role = self.role or 'clear'
        # Explicit research trigger for Rule 17 escalation, not statutory thresholds.
        emergency = role in ('stand_on','overtaken') and risk and t < (75 if role == 'overtaken' else 40)
        if role in ('stand_on','overtaken') and not emergency:
            return self.original_heading, self.original_speed, role, False
        reference = self.original_heading if self.role else route
        offsets = [0, 15, 30, 45, 60, 90, -15, -30, -60, -90]
        if role in ('head_on','give_way') or emergency:
            offsets = [15,30,45,60,90]  # deliberately conservative supported manoeuvres
        if self.mode == 'cpa':
            return (wrap(reference+radians(45)), min(2.0,self.cruise_speed), role, False) if self.role else (route,self.cruise_speed,role,False)
        candidates = []
        for offset in offsets:
            course = wrap(reference+radians(offset))
            for speed in (0.0,self.cruise_speed/2,self.cruise_speed):
                v, obstacle = own, target
                extra = list(others)
                minimum, safe = float('inf'), True
                travel_time = 0
                for _ in range(self.horizon):
                    nxt, onxt = step(v,course,speed,1,self.model), advance(obstacle,1)
                    extra_next = [advance(o,1) for o in extra]
                    clearance = min([swept_clearance(v,nxt,obstacle,onxt)] + [swept_clearance(v,nxt,o,n) for o,n in zip(extra,extra_next)])
                    extra = extra_next
                    if polygons:
                        clearance = min(clearance, *(polygon_clearance(v,nxt,p) for p in polygons))
                    minimum = min(minimum,clearance)
                    if clearance < self.margin:
                        safe = False
                        break
                    v, obstacle = nxt,onxt
                    travel_time += 1
                    if hypot(v.x-goal.x,v.y-goal.y) < 10:
                        break
                if safe:
                    cost = hypot(v.x-goal.x,v.y-goal.y) + .2*travel_time + 10*abs(wrap(course-route))
                    if self.previous_course is not None:
                        cost += 12*abs(wrap(course-self.previous_course))
                    candidates.append((cost,course,speed))
        if not candidates:
            # No safety guarantee: maintain heading and decelerate, report infeasibility.
            return own.heading,0.0,role,True
        _, course,speed = min(candidates)
        self.previous_course = course
        return course,speed,role,False
