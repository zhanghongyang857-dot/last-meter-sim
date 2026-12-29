"""Run several Webots simulations at the same time (each run is step-synchronous, so results do not depend on load)."""
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Lock

ROOT = Path(__file__).resolve().parents[1]
WORKERS = int(os.environ.get("LM_WORKERS", 5))
_lock = Lock()


def _one(job):
    out, env = job
    out.unlink(missing_ok=True)
    env = dict(os.environ, LM_KEEP_TMP="1", LM_QUIT_ON_DONE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               VECLIB_MAXIMUM_THREADS="1", LM_OUT=str(out), **env)
    for _ in range(2):              # one more try if Webots hangs at start-up
        with _lock:                 # do not start two instances in the same moment
            time.sleep(0.7)
        subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "240"], env=env,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if out.exists():
            return


def run_all(jobs):
    """jobs: list of (output json path, extra environment)."""
    with ThreadPoolExecutor(WORKERS) as ex:
        list(ex.map(_one, jobs))
