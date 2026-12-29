"""Unattended CARLA-Air batches of the study: (re)start the simulator when needed, resume finished rows.

    python -m xv.supervise --plan main            (default server: RPC 2000, AirSim 41451)
    python -m xv.supervise --plan aux --port 2010 --airsim-port 41461      (second simulator)
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]                       # repository root
EXP = ROOT / "experiments" / "r1_final"
RES, LOGS = EXP / "results", EXP / "logs"
CARLAAIR = Path(os.environ.get("CARLAAIR_HOME", Path.home() / "CarlaAir-v0.1.7"))    # CARLA-Air install folder
PY = sys.executable                                               # the interpreter running this script

N = "0-39"
N2 = "0-29"         # first pass; raise and rerun to extend (finished rows are skipped)
SHIFT = [dict(variant="V1", routes="left", methods="SHIFT", seeds="0-19", out="shift.csv", tag="r14", set=["r_uav=14"]),
         dict(variant="V1", routes="left", methods="SHIFT", seeds="0-19", out="shift.csv", tag="v10", set=["v_uav=10"]),
         dict(variant="V1", routes="left", methods="SHIFT", seeds="0-19", out="shift.csv", tag="far", ep=["uav_start=60:100"])]
REP = [dict(variant="V1", routes="left", methods="Ego-only,Static*,X-VAO", seeds="0-9", out="rep.csv", tag=f"rep{i}")
       for i in (1, 2, 3)]
PLANS = {
    # in order of priority; every job is resumable
    "all": [
        dict(variant="V1", routes="left", methods="MAIN", seeds=N, out="main.csv"),                 # main comparison
        dict(variant="V1", routes="left,straight", methods="INTENT", seeds=N2, out="intent.csv"),   # maneuver intent
        dict(variant="V2", routes="left", methods="MAIN", seeds=N2, out="main.csv"),
        dict(variant="V3", routes="left", methods="MAIN", seeds=N2, out="main.csv"),
        dict(variant="V3", routes="left", methods="ABL", seeds=N2, out="abl.csv"),                  # ablations
        *SHIFT,       # shifted conditions: vantage point tuned for the nominal condition vs. retuned vs. X-VAO
        *REP,         # run-to-run repeatability of the simulator
    ],
}


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(1.0)
        return s.connect_ex(("127.0.0.1", port)) == 0


def start_server(port: int, airsim_port: int, log) -> subprocess.Popen:
    env = dict(os.environ, __NV_PRIME_RENDER_OFFLOAD="1", __GLX_VENDOR_LIBRARY_NAME="nvidia",
               __VK_LAYER_NV_optimus="NVIDIA_only")
    icd = [str(p) for d in ("/usr/share/vulkan/icd.d", "/etc/vulkan/icd.d") for p in Path(d).glob("nvidia*.json")]
    if icd:
        env["VK_ICD_FILENAMES"] = ":".join(icd)
    args = [str(CARLAAIR / "CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping"), "CarlaUE4", "/Game/Carla/Maps/Town10HD",
            "-RenderOffScreen", f"-carla-rpc-port={port}", "-quality-level=Low", "-TexturePoolSize=2048", "-unattended",
            "-nosound"]
    if airsim_port != 41451:                         # second simulator: its own AirSim API port
        src = json.loads((Path.home() / "Documents/AirSim/settings.json").read_text())
        src["ApiServerPort"] = airsim_port
        f = LOGS / f"airsim_settings_{airsim_port}.json"
        f.write_text(json.dumps(src, indent=1))
        args.append(f"-settings={f}")
    proc = subprocess.Popen(args, stdout=open(LOGS / f"server_{port}.log", "a"), stderr=subprocess.STDOUT, env=env,
                            start_new_session=True)
    for _ in range(120):
        if port_open(port) and port_open(airsim_port):
            time.sleep(15)
            return proc
        time.sleep(2)
    raise RuntimeError("CarlaAir did not come up")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", default="main")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--airsim-port", type=int, default=41451)
    ap.add_argument("--max-restarts", type=int, default=30)
    args = ap.parse_args()
    LOGS.mkdir(parents=True, exist_ok=True)
    RES.mkdir(parents=True, exist_ok=True)
    log = open(LOGS / f"supervise_{args.plan}.log", "a")
    restarts, proc = 0, None
    for job in PLANS[args.plan]:
        while True:
            if not (port_open(args.port) and port_open(args.airsim_port)):
                print(f"[{time.ctime()}] starting CarlaAir on {args.port}", file=log, flush=True)
                proc = start_server(args.port, args.airsim_port, log)
                restarts += 1
            cmd = [PY, "-u", "-m", "xv.run_live", "--variant", job["variant"], "--routes", job["routes"], "--methods",
                   job["methods"], "--seeds", job["seeds"], "--out", str(RES / job["out"]), "--tag", job.get("tag", ""),
                   "--port", str(args.port), "--airsim-port", str(args.airsim_port)]
            for x in job.get("set", []):
                cmd += ["--set", x]
            for x in job.get("ep", []):
                cmd += ["--ep", x]
            print(f"[{time.ctime()}] job {job}", file=log, flush=True)
            rc = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
            if rc == 0:
                break
            print(f"[{time.ctime()}] job failed rc={rc}; restarts so far {restarts}", file=log, flush=True)
            if restarts >= args.max_restarts:
                sys.exit("too many restarts")
            if proc is not None and proc.poll() is None:      # client-side failure: restart our own server
                proc.terminate()
                time.sleep(10)
            elif port_open(args.port):
                sys.exit(f"server on {args.port} was not started by this supervisor; stop it and rerun")
    print(f"[{time.ctime()}] plan {args.plan} complete", file=log, flush=True)


if __name__ == "__main__":
    main()
