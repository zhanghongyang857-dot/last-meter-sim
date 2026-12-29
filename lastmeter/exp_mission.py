"""Controller side of the full-mission test. Truth snapshots are recorded only for scoring."""
import json
import os

from .mission import Mission
from .truth import TruthListener


def run(robot, io):
    truth = TruthListener(robot, io.dt_ms)
    snaps = {}

    def on_event(name):
        for _ in range(2):
            io.step()
        snaps.setdefault(name, truth.update())

    m = Mission(robot, io, on_event=on_event)
    traj = []
    tick = m.agent.tick

    def tick_and_record():
        t = tick()
        p = truth.update()
        if p and (not traj or p[0] - traj[-1][0] >= 0.25):
            traj.append(p)
        return t

    m.agent.tick = tick_and_record
    try:
        result = m.run()
        status = "completed"
    except SystemExit:
        result, status = m.result, "simulation ended"
    out = {"status": status, "result": result, "status_log": m.status, "events": m.events,
           "truth_at": snaps, "trajectory": traj, "stops": m.monitor.stops, "replans": m.monitor.replans,
           "backoffs": m.monitor.backoffs}
    with open(os.environ["LM_OUT"], "w") as f:
        json.dump(out, f, indent=1, default=float)
    print("MISSION done", status)
