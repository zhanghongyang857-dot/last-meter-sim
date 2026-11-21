"""Controller side of the navigation (T5) and parking (T6) tests.

nav:  start -> card view -> pickup LM_PICKUP -> drop-off LM_DROPOFF; at each stop the referee's truth
      checks whether the footprint is fully inside the 70 x 70 cm box.
park: the referee drops the robot near the pre-park point with an error the robot does not know;
      the robot only assumes it is "near the pre-park point", relocalises with ICP and parks.
Truth (TruthListener) is used only to score. Results go to LM_OUT (JSON).
"""
import json
import math
import os

from . import arena as A
from .behaviours import Agent
from .truth import TruthListener


def stop_report(agent, truth, zone):
    for _ in range(3):
        agent.tick()
    t, x, y, yaw = truth.update()
    est = agent.pose
    fp = A.footprint_corners(x, y, yaw)
    return {
        "zone": zone.name, "truth": [x, y, yaw], "estimate": list(est),
        "centre_error_cm": 100 * math.hypot(x - zone.x, y - zone.y),
        "heading_error_deg": math.degrees(abs((yaw - zone.yaw + math.pi) % (2 * math.pi) - math.pi)),
        "footprint_inside": A.inside(zone, fp),
        "estimate_error_cm": 100 * math.hypot(est[0] - x, est[1] - y),
        "time": t,
    }


def run_nav(robot, io):
    truth = TruthListener(robot, io.dt_ms)
    agent = Agent(robot, io)
    k, j = int(os.environ["LM_PICKUP"]), int(os.environ["LM_DROPOFF"])
    stops = []
    t0 = io.time()
    for zone in (A.CARD_VIEW, A.PICKUPS[k], A.DROPOFFS[j]):
        ok = agent.go_to((zone.x, zone.y), zone.yaw, v_max=0.5)
        rep = stop_report(agent, truth, zone)
        rep["arrived"] = ok
        stops.append(rep)
    return {"pickup": k, "dropoff": j, "stops": stops, "duration_s": io.time() - t0}


def run_park(robot, io):
    truth = TruthListener(robot, io.dt_ms)
    bay = A.PARK_BAY
    guess = (bay.x - 1.0, bay.y, bay.yaw)
    agent = Agent(robot, io, start_guess=guess)
    t0 = io.time()
    res = agent.park(bay)
    for _ in range(5):
        agent.tick()
    _, x, y, yaw = truth.update()
    wheels = A.wheel_corners(x, y, yaw)
    wheels_out = sum(not A.inside(bay, w) for w in wheels)
    fx, fy = math.cos(bay.yaw), math.sin(bay.yaw)
    dx, dy = x - bay.x, y - bay.y
    head = math.degrees((yaw - bay.yaw + math.pi) % (2 * math.pi) - math.pi)
    score = max(0, 20 - 5 * wheels_out - (5 if abs(head) > 15 else 0))
    return {**res, "lateral_cm": 100 * (-dx * fy + dy * fx), "along_cm": 100 * (dx * fx + dy * fy),
            "heading_deg": head, "wheels_out": wheels_out, "score": score, "duration_s": io.time() - t0}


def run(robot, io, mode):
    res = {"nav": run_nav, "park": run_park, "avoid": run_avoid}[mode](robot, io)
    with open(os.environ["LM_OUT"], "w") as f:
        json.dump(res, f, indent=2)
    print(mode.upper(), "done", json.dumps(res)[:600])


def run_avoid(robot, io):
    """start -> card view -> pickup -> drop-off with random static boxes (and optionally the moving box)."""
    from .avoid import ObstacleMonitor
    truth = TruthListener(robot, io.dt_ms)
    events = []
    log = lambda kind, **kw: events.append({"t": io.time(), "event": kind, **kw})  # noqa: E731
    agent = Agent(robot, io, log=log, inflate=0.38)
    mon = ObstacleMonitor(agent, log=log)
    k, j = int(os.environ["LM_PICKUP"]), int(os.environ["LM_DROPOFF"])
    t0 = io.time()
    stops = []
    for zone in (A.CARD_VIEW, A.PICKUPS[k], A.DROPOFFS[j]):
        ok = agent.go_to((zone.x, zone.y), zone.yaw, v_max=0.5, timeout=90, on_step=mon)
        rep = stop_report(agent, truth, zone)
        rep["arrived"] = ok
        stops.append(rep)
    return {"pickup": k, "dropoff": j, "stops": stops, "duration_s": io.time() - t0,
            "stop_events": mon.stops, "yields": mon.yields, "policy": mon.policy, "replans": mon.replans, "events": events,
            "mapped_obstacle_cells": [agent.map.centre(i, j) for i, j in zip(*agent.map.dynamic.nonzero())][::3]}
