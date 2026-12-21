"""Executor latency, drop-rate and resource benchmark (task §7).

Runs scan_fault + nav_metrics in the same process under /perf namespace:
  - Fixed 60 s @ 50 Hz LaserScan (3,000 frames, strictly unique timestamps)
  - Synchronized 30 Hz Odometry on /perf/truth
  - Matrix: executor in {single, multi2} x rate in {1.0, 2.0}
  - 1 warmup (excluded) + 5 replicates per combination = 20 formal trials
  - Alternates execution order across combinations to limit thermal drift
"""

import argparse
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import pandas as pd
import rclpy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from analysis.perf_summary import compute_trial_metrics, summarize_and_plot


CLK_TCK = os.sysconf(os.sysconf_names["SC_CLK_TCK"])


def read_proc_cpu_ticks(pid):
    try:
        stat = Path(f"/proc/{pid}/stat").read_text().split()
        return int(stat[13]) + int(stat[14])
    except (FileNotFoundError, IndexError, ValueError):
        return 0


def read_proc_vmhwm_mib(pid):
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmHWM:"):
                return int(line.split()[1]) / 1024.0
    except (FileNotFoundError, ValueError):
        pass
    return float("nan")


def run_single_trial(executor, rate, replicate, duration_s, hz, work_dir, domain_id):
    work_dir = Path(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    for f in ("perf_ingress.csv", "perf_rx.csv", "replay_index.csv"):
        p = work_dir / f
        if p.exists():
            p.unlink()

    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    gw_bin = Path(get_package_prefix("nav_task")) / "lib/nav_task/gateway"
    env = os.environ.copy()

    cmd = [
        str(gw_bin),
        "--ros-args",
        "-r",
        "__ns:=/perf",
        "-r",
        "/scan_raw:=/perf/scan_raw",
        "-r",
        "/scan:=/perf/scan",
        "-r",
        "/truth:=/perf/truth",
        "-r",
        "/bumper:=/perf/bumper",
        "-r",
        "/tasks/events:=/perf/tasks/events",
        "-r",
        "/evaluation/stop:=/perf/evaluation/stop",
        "-p",
        f"dir:={work_dir}",
        "-p",
        "fault_mode:=passthrough",
        "-p",
        "perf_mode:=true",
        "-p",
        f"executor:={executor}",
    ]
    with (work_dir / "gateway.log").open("wb") as log:
        proc = sp.Popen(cmd, stdout=log, stderr=sp.STDOUT, env=env)

    rclpy.init()
    node = rclpy.create_node("perf_replayer", namespace="perf")
    scan_pub = node.create_publisher(LaserScan, "scan_raw", QoSProfile(depth=100))
    truth_pub = node.create_publisher(Odometry, "truth", QoSProfile(depth=100))

    # Wait for DDS discovery of gateway subscribers
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        if (
            scan_pub.get_subscription_count()
            and truth_pub.get_subscription_count()
            and node.count_subscribers("/perf/scan")
        ):
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.3)

    cpu_start = read_proc_cpu_ticks(proc.pid)
    total_frames = int(round(duration_s * hz))
    eff_hz = hz * rate
    period_s = 1.0 / eff_hz
    odom_interval = 1.0 / (30.0 * rate)

    scan_msg = LaserScan()
    scan_msg.header.frame_id = "base_scan"
    scan_msg.range_min = 0.12
    scan_msg.range_max = 3.5
    scan_msg.ranges = [1.5 + 0.01 * (k % 20) for k in range(360)]

    odom_msg = Odometry()
    odom_msg.header.frame_id = "world"
    odom_msg.pose.pose.orientation.w = 1.0

    replay_rows = []
    t0 = time.monotonic()
    next_scan = t0
    next_odom = t0

    j = 0
    for i in range(total_frames):
        now = time.monotonic()
        wait = next_scan - now
        if wait > 0:
            time.sleep(wait)
        now = time.monotonic()
        while j < round(duration_s * 30) and j * hz <= i * 30:
            odom_msg.header.stamp.sec = 100 + j // 30
            odom_msg.header.stamp.nanosec = (j % 30) * 1000000000 // 30
            odom_msg.pose.pose.position.x = -1.5 + 0.001 * j
            truth_pub.publish(odom_msg)
            j += 1

        stamp_sec = 100 + i // int(hz)
        stamp_nsec = (i % int(hz)) * int(1e9 // int(hz))
        scan_msg.header.stamp.sec = stamp_sec
        scan_msg.header.stamp.nanosec = stamp_nsec
        sent_ns = time.monotonic_ns()
        scan_pub.publish(scan_msg)
        replay_rows.append((i, stamp_sec, stamp_nsec, sent_ns))
        next_scan += period_s

    wall_s = time.monotonic() - t0
    actual_rate = (total_frames / max(1e-6, wall_s)) / hz

    # Allow DDS queue to drain completely before stopping gateway
    time.sleep(0.5)
    cpu_end = read_proc_cpu_ticks(proc.pid)
    peak_rss_mib = read_proc_vmhwm_mib(proc.pid)
    cpu_pct = 100.0 * ((cpu_end - cpu_start) / CLK_TCK) / max(1e-6, wall_s + 0.5)

    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except sp.TimeoutExpired:
        proc.kill()
        proc.wait()

    node.destroy_node()
    rclpy.shutdown()

    replay_df = pd.DataFrame(
        replay_rows, columns=["frame_id", "stamp_sec", "stamp_nsec", "sent_ns"]
    )
    replay_df.to_csv(work_dir / "replay_index.csv", index=False)

    ingress_path = work_dir / "perf_ingress.csv"
    rx_path = work_dir / "perf_rx.csv"
    if not ingress_path.exists() or not rx_path.exists():
        return dict(
            executor=executor,
            rate=rate,
            replicate=replicate,
            valid=False,
            reason="MISSING_PERF_OUTPUT",
            wall_s=wall_s,
            actual_rate=actual_rate,
            peak_rss_mib=peak_rss_mib,
            cpu_pct=cpu_pct,
        )

    ingress_df = pd.read_csv(ingress_path)
    rx_df = pd.read_csv(rx_path)
    metrics = compute_trial_metrics(replay_df, ingress_df, rx_df)
    check = pd.read_csv(work_dir / "truth_check.csv").iloc[0]
    assert (
        j == round(duration_s * 30) == check.frames
        and abs(check.path_m - 0.001 * (j - 1)) < 1e-7
    ), check
    assert navproc.poll() is None
    metrics.update(
        truth_frames=j,
        truth_path_m=check.path_m,
        executor=executor,
        rate=rate,
        replicate=replicate,
        wall_s=wall_s,
        actual_rate=actual_rate,
        peak_rss_mib=peak_rss_mib,
        cpu_pct=cpu_pct,
        external_nav2="external_idle",
    )
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--hz", type=float, default=50.0)
    parser.add_argument("--replicates", type=int, default=5)
    parser.add_argument("--warmup-duration", type=float, default=5.0)
    parser.add_argument("--domain", type=int, default=77)
    parser.add_argument("--out", default="reports/perf_executor.csv")
    args = parser.parse_args()

    combos = [("single", 1.0), ("multi2", 1.0), ("single", 2.0), ("multi2", 2.0)]
    work_root = Path(".runtime/perf2")
    work_root.mkdir(parents=True, exist_ok=True)

    print(f"=== Warmup ({args.warmup_duration}s per combo, excluded) ===", flush=True)
    for ex, rate in combos:
        m = run_single_trial(
            ex,
            rate,
            0,
            args.warmup_duration,
            args.hz,
            work_root / f"warmup_{ex}_{rate:.0f}x",
            args.domain,
        )
        print(
            f"  warmup {ex:6s} {rate:.0f}x: valid={m['valid']} matched={m.get('matched_count')} "
            f"p95={m.get('p95_ms', float('nan')):.3f}ms",
            flush=True,
        )

    rows = []
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    print(
        f"=== Formal ({args.replicates}x4={args.replicates * 4} trials, {args.duration}s @ {args.hz}Hz) ===",
        flush=True,
    )
    for rep in range(1, args.replicates + 1):
        for ex, rate in combos:
            m = run_single_trial(
                ex,
                rate,
                rep,
                args.duration,
                args.hz,
                work_root / f"{ex}_{rate:.0f}x_r{rep}",
                args.domain,
            )
            rows.append(m)
            pd.DataFrame(rows).to_csv(out_path, index=False)
            print(
                f"  [{len(rows):2d}/{args.replicates * 4}] {ex:6s} {rate:.0f}x r{rep}: "
                f"valid={m['valid']} in={m.get('input_count')} rx={m.get('received_count')} "
                f"drop_ext={m.get('replay_to_ingress_drop_rate', 0):.4f} "
                f"drop_int={m.get('ingress_to_rx_drop_rate', 0):.4f} "
                f"p95={m.get('p95_ms', float('nan')):.3f}ms "
                f"rss={m.get('peak_rss_mib', float('nan')):.1f}MiB "
                f"cpu={m.get('cpu_pct', float('nan')):.1f}%",
                flush=True,
            )

    print("=== Summary ===", flush=True)
    summarize_and_plot(str(out_path))


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = "77"
    with open(".runtime/perf_nav.log", "w") as log:
        navproc = sp.Popen(
            [
                "ros2",
                "launch",
                "nav2_bringup",
                "navigation_launch.py",
                "use_composition:=False",
                "autostart:=False",
            ],
            stdout=log,
            stderr=sp.STDOUT,
            process_group=0,
        )
        try:
            time.sleep(3)
            assert "controller_server" in Path(".runtime/perf_nav.log").read_text()
            main()
        finally:
            navproc.send_signal(signal.SIGINT)
            try:
                navproc.wait(timeout=8)
            except sp.TimeoutExpired:
                os.killpg(navproc.pid, signal.SIGKILL)
