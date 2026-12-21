"""Bound a complete local run and its child processes."""

import os
import signal
import subprocess as sp
import sys
import time
import shutil
from pathlib import Path


def resources():
    values = {
        l.split(":")[0]: int(l.split()[1])
        for l in Path("/proc/meminfo").read_text().splitlines()
    }
    gpu = sp.run(
        [
            "nvidia-smi",
            "--query-gpu=memory.free,utilization.gpu",
            "--format=csv,noheader,nounits",
        ],
        capture_output=True,
        text=True,
        timeout=4,
    )
    free, busy = (
        map(int, gpu.stdout.splitlines()[0].split(","))
        if not gpu.returncode
        else (0, 100)
    )
    cpu = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
    return [
        values["MemAvailable"] // 1024,
        (values["SwapTotal"] - values["SwapFree"]) // 1024,
        shutil.disk_usage(".").free // 2**30,
        free,
        busy,
        sum(cpu),
        cpu[3],
    ]


def check():
    global previous, overload
    mem, swap, disk, vram, gpu, total, idle = resources()
    load = 100 * (1 - (idle - previous[1]) / max(1, total - previous[0]))
    previous = total, idle
    with open(".runtime/budget.csv", "a") as f:
        print(time.time(), mem, swap, disk, vram, gpu, round(load, 1), sep=",", file=f)
    overload = overload + 1 if load > 85 or gpu > 90 else 0
    if Path("runs").exists() and int(sp.check_output(["du","-sm","runs"]).split()[0])>=8100:
        raise SystemExit("Archive approaching 8 GiB")
    if mem < 4096 or disk < 35 or vram < 2048 or swap > 1024 or overload >= 3:
        raise SystemExit("Resource reserve reached. See .runtime/budget.csv")


previous = (0, 0)
overload = 0
check()
p = sp.Popen(sys.argv[1:], start_new_session=True)


def stop(*args):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop)
try:
    while True:
        try:
            sys.exit(p.wait(timeout=5))
        except sp.TimeoutExpired:
            check()
finally:
    # Launch may create a separate process group. Limit cleanup to the
    # private session assigned to this invocation, never other ROS users.
    def children():
        for path in Path('/proc').glob('[0-9]*'):
            pid=int(path.name)
            try:
                if os.getsid(pid)==p.pid:yield pid
            except ProcessLookupError:pass
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:p.wait(7)
        except sp.TimeoutExpired:pass
    for sig in (signal.SIGTERM,signal.SIGKILL):
        remaining=list(children())
        if not remaining:break
        for pid in remaining:
            try:
                if os.getsid(pid)==p.pid:os.kill(pid,sig)
            except ProcessLookupError:pass
        time.sleep(.3)
    p.wait()
