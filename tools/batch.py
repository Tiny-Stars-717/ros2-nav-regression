"""Serial isolated episodes. Inputs are sealed before launch."""

import argparse
import json
import math
import random
import subprocess
import traceback
from seal import bind, fingerprint
from pathlib import Path
from trial import execute, sha
from reference import astar
from world import scene, map_for


def plan(dev, radius, full=False, blackout_start_s=3.0, blackout_end_s=4.0):
    if not (0 <= blackout_start_s < blackout_end_s and math.isfinite(blackout_end_s)):
        raise ValueError("Expected finite 0 <= blackout_start_s < blackout_end_s")
    for seed in range(5) if dev else range(100, 120 if full else 105):
        rd = random.Random(seed)
        sign = (-1) ** (seed // 2)
        start = round(-rd.uniform(1.35, 1.7), 2)
        goal = round(rd.uniform(1.35, 1.7), 2)
        y = sign * round(rd.uniform(0.89, 1.14), 2)
        gy = sign * round(rd.uniform(0.89, 1.14), 2)
        assert min(abs(y), abs(gy)) > 0.45 + 0.22 and max(abs(y), abs(gy)) < 1.95 - 0.22
        for scenario in (
            ["S2", "S3"]
            if dev and full
            else ["S4" if seed % 2 else "S1"]
            if dev
            else (["S1", "S2", "S3", "S4"] if full else ["S1", "S4"])
        ):
            order = "AB" if (seed + int(scenario in ("S2", "S4"))) % 2 == 0 else "BA"
            for v in order:
                r = (
                    (0.56 if v == "A" else 0.84)
                    if dev and not full
                    else (0.70 if v == "A" else radius)
                )
                record = dict(
                    run_id=f"{scenario}-{seed}-{v}",
                    scenario=scenario,
                    seed=seed,
                    variant=v,
                    x=start,
                    y=y,
                    gx=goal,
                    gy=gy,
                    radius=r,
                    trigger_s=blackout_start_s if scenario == "S4" else None,
                )

                if full:
                    record.update(
                        door_width_m=None,
                        cart_x=None,
                        cart_y=None,
                        cart_vy=None,
                        duration_s=None,
                    )
                    if scenario == "S2":
                        record.update(
                            y=round((y - sign) * 1.5, 2),
                            gy=round((gy - sign) * 1.5, 2),
                            door_width_m=1.0,
                        )
                    if scenario == "S3":
                        record.update(
                            trigger_s=2.0,
                            duration_s=3.2,
                            cart_x=0.30,
                            cart_y=sign * 1.75,
                            cart_vy=-sign * 0.35,
                        )
                if scenario == "S4":
                    record.update(
                        blackout_start_s=blackout_start_s, blackout_end_s=blackout_end_s
                    )
                yield record


def store(p, item):
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(item, sort_keys=True, indent=2, allow_nan=False))
    tmp.replace(p)


def collect(d, row, elapsed):
    import numpy as np
    from trial import read

    ev = list(map(json.loads, (d / "events.jsonl").read_text().splitlines()))
    assert [e["seq"] for e in ev] == list(range(1, len(ev) + 1))
    assert sum(e["state"] == "FINISHED" for e in ev) == 1
    end = ev[-1]
    assert end["id"] == row["run_id"] and end["result"], "missing terminal identity"
    assert end["result"] not in ["UNCONFIRMED", "UNAVAILABLE"]
    assert end["reason"] not in ["CLOCK_STOP", "NAV_OFFLINE", "NO_RESPONSE"]
    active = next(
        (e for e in ev if e["state"] == "ACTIVE"),
        next(e for e in ev if e["state"] == "SENDING"),
    )
    t0, t1 = active["sim"], end["sim"]
    tr = read(d / "trace.csv")
    assert len(tr) > 2 and tr["stamp"][0] <= t0 and tr["stamp"][-1] >= t1
    assert t1 >= t0 and all(
        np.isfinite(tr[k]).all() for k in ("stamp", "x", "y", "yaw")
    )
    tx = tr["stamp"]
    assert np.all(np.diff(tx) > 0) and np.max(np.diff(tx)) < 0.2
    tm = np.r_[np.arange(t0, t1, 0.1), t1]
    x, y, yaw = [
        np.interp(tm, tx, np.unwrap(tr[k]) if k == "yaw" else tr[k])
        for k in ["x", "y", "yaw"]
    ]
    error = float(np.hypot(x[-1] - row["gx"], y[-1] - row["gy"]))
    ang = abs(math.degrees(math.remainder(yaw[-1], math.tau)))
    assert (d / "covered").exists(), "terminal trace not confirmed"
    contact = False
    with open(d / "contact.csv") as f:
        assert next(f) and (first := next(f))
        import itertools

        for l in itertools.chain([first], f):
            if l.rstrip().endswith(",1") and t0 <= float(l.split(",")[0]) <= t1:
                contact = True
                break
    scans = read(d / "scans.csv")
    st = scans["stamp"]
    start = round(t0 + row.get("blackout_start_s", 3.0), 9)
    finish = round(t0 + row.get("blackout_end_s", 4.0), 9)
    window = (st >= start) & (st < finish)
    drop = scans["forward"] == 0
    fault = row["scenario"] == "S4"
    passed = bool(
        np.array_equal(drop, window if fault else np.zeros_like(drop))
        and (not fault or drop.sum() > 0)
    )
    gap = None
    resume = None
    recovery = "not_exposed"
    if fault and passed:
        before = st[st < start]
        after = st[st >= finish]
        if len(after) and len(before):
            ts = after[0]
            gap = float(ts - before[-1])
            dist = np.hypot(x - row["gx"], y - row["gy"])
            idx = np.where(
                (tm >= ts) & (tm <= ts + 10) & (dist <= np.interp(ts, tm, dist) - 0.1)
            )[0]
            if idx.size:
                resume = float(tm[idx[0]] - ts)
                recovery = "resumed"
            else:
                recovery = "not_resumed" if t1 >= ts + 10 else "censored"
        else:
            passed = False
    if row["scenario"] == "S3":
        cart = read(d / "cart.csv")
        assert (
            len(cart) > 5 and cart["stamp"][0] <= t0 and cart["stamp"][-1] >= t1 - 0.2
        ), "missing cart odometry"
        if not contact and t1 - t0 > 5.5:
            assert (
                abs(cart["y"][-1] - row["cart_y"] - row["cart_vy"] * row["duration_s"])
                < 0.10
            ), "incomplete crossing"
    map_id = map_for(row["scenario"])
    success = (
        end["result"] == "SUCCEEDED"
        and not end["reason"]
        and error <= 0.25
        and ang <= 15
        and not contact
    )
    reason = (
        "COLLISION" if contact else end["reason"] or ("" if success else "POSE_ERROR")
    )
    return dict(
        **row,
        business_reason=end["reason"],
        session_id=end["session"],
        goal_uuid=end["uuid"] or None,
        action_result=end["result"],
        status="success" if success else "failure",
        reason=reason,
        task_id=end["id"],
        timeout=end["reason"] == "TIMEOUT",
        contact=contact,
        goal_error_m=error,
        yaw_error_deg=ang,
        path_m=float(np.hypot(np.diff(x), np.diff(y)).sum()),
        sim_s=t1 - t0,
        wall_s=end["steady"] - active["steady"],
        total_wall_s=elapsed,
        rtf=(t1 - t0) / max(0.001, end["steady"] - active["steady"]),
        scan_gap_s=gap,
        resume_s=resume,
        injection_ok=passed,
        recovery=recovery,
        drops=int(drop.sum()),
        raw_window=int(window.sum()),
        start=t0,
        end=t1,
        config_hash=sha(d / "nav.yaml"),
        map_hash=sha(d / f"{map_id}.pgm"),
        world_hash=sha(d / f"{map_id}.sdf"),
        valid=True,
    )


def batch(base, rows, limit=1000):
    base.mkdir(parents=True, exist_ok=True)
    commit, build_hash = fingerprint(base)
    scene(base)
    bind(
        base / "defaults.json",
        dict(
            mode=base.name,
            robot_radius_m=0.22,
            timeout_s=90,
            max_retries=0,
            executor="single",
            nav=sha(base / "nav.yaml"),
            map=sha(base / "aisle.pgm"),
            world=sha(base / "aisle.sdf"),
            bridge=sha(base / "bridge.yaml"),
        ),
    )
    if any(r["scenario"] == "S2" for r in rows):
        (base / "door").mkdir(exist_ok=True)
        scene(base / "door", scenario="S2")
    for r in rows:
        world_dir = base / "door" if r["scenario"] == "S2" else base
        r["reference_m"] = astar(
            world_dir / f"{map_for(r['scenario'])}.pgm",
            r["x"],
            r["y"],
            r["gx"],
            r["gy"],
        )
    manifest = base / "manifest.json"
    bind(manifest, rows)
    assert len({r["run_id"] for r in rows}) == len(rows)
    outputs = []
    for row in rows[:limit]:
        map_id = map_for(row["scenario"])
        if int(subprocess.check_output(["du", "-sm", "runs"]).split()[0]) >= 7900:
            raise RuntimeError("Run archive approaching 8 GiB")
        for attempt in range(1, 4):
            d = base / row["run_id"] / str(attempt)
            dst = d / "result.json"
            if dst.exists():
                result = json.loads(dst.read_text())
                bind(d / "complete.json", dict(result_hash=sha(dst)))
                assert result["manifest_hash"] == sha(manifest)
                assert result["commit"] == commit and result["build_hash"] == build_hash
                assert result["attempt"] == attempt and all(
                    result[k] == v for k, v in row.items()
                )
                if result["valid"]:
                    for key, name in (
                        ("config_hash", "nav.yaml"),
                        ("world_hash", f"{map_id}.sdf"),
                        ("map_hash", f"{map_id}.pgm"),
                    ):
                        assert result[key] == sha(d / name), name
                    assert json.loads((d / "input.json").read_text()) == row
                    outputs.append(result)
                    break
                continue
            print(d, flush=True)
            try:
                if d.exists():
                    lines = (
                        (d / "events.jsonl").read_text().splitlines()
                        if (d / "events.jsonl").exists()
                        else []
                    )
                    if not lines or json.loads(lines[-1])["state"] != "FINISHED":
                        raise RuntimeError("INTERRUPTED")
                    elapsed = (d / "events.jsonl").stat().st_mtime - (
                        d / "input.json"
                    ).stat().st_mtime
                else:
                    elapsed = execute(d, row)
                result = collect(d, row, elapsed)
            except Exception as ex:
                traceback.print_exc()
                d.mkdir(parents=True, exist_ok=True)
                contacts = d / "contact.csv"
                collision = (
                    any(l.endswith(",1") for l in contacts.read_text().splitlines())
                    if contacts.exists()
                    else None
                )
                result = dict(
                    **row,
                    valid=False,
                    status="invalid",
                    reason=repr(ex),
                    contact=collision,
                )
                if (d / "events.jsonl").exists():
                    for line in (d / "events.jsonl").read_text().splitlines():
                        try:
                            ev = json.loads(line)
                        except ValueError:
                            continue
                        if ev["state"] == "FINISHED":
                            result.update(
                                action_result=ev["result"],
                                task_id=ev["id"],
                                business_reason=ev["reason"],
                            )
            result.update(
                attempt=attempt,
                trace_id=row["run_id"] + "-" + str(attempt),
                manifest_hash=sha(manifest),
                commit=commit,
                build_hash=build_hash,
                protocol="M3.0" if "door_width_m" in row else "M1.2",
                world=map_id,
            )
            store(dst, result)
            bind(d / "complete.json", dict(result_hash=sha(dst)))
            if result["valid"]:
                outputs.append(result)
                break
        else:
            print("MISSING after three attempts", d, flush=True)
    if len(outputs) != len(rows[:limit]):
        raise RuntimeError("Batch incomplete; inspect invalid attempts")
    return outputs


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["dev", "formal", "smoke"])
    parser.add_argument("--limit", type=int, default=100)
    parser.add_argument("--root", type=Path, default=Path("runs/v21"))
    parser.add_argument("--blackout-start-s", type=float, default=3.0)
    parser.add_argument("--blackout-end-s", type=float, default=4.0)
    args = parser.parse_args()
    if args.mode != "smoke" and (args.blackout_start_s, args.blackout_end_s) != (
        3.0,
        4.0,
    ):
        parser.error("Use smoke for a custom window. Formal S4 uses [3,4).")
    path = args.root / args.mode
    lock = args.root / "frozen.json"
    if args.mode == "smoke" and not lock.exists():
        lock = Path("experiments/frozen.json")
    dev = args.mode == "dev"
    radius = None if dev else json.loads(lock.read_text())["radius"]
    rows = list(
        plan(
            dev,
            radius,
            blackout_start_s=args.blackout_start_s,
            blackout_end_s=args.blackout_end_s,
        )
    )
    if args.mode == "smoke":
        rows = rows[:1] + rows[2:3]
    out = batch(path, rows, args.limit)
    if dev and len(out) == len(rows):
        assert all(v["injection_ok"] for v in out)

        def rank(r):
            group = [v for v in out if v["radius"] == r]
            return [
                sum(v["contact"] for v in group),
                sum(v["status"] != "success" for v in group),
                sum(v["sim_s"] for v in group),
            ]

        record = dict(
            radius=min([0.56, 0.84], key=rank),
            selection={str(r): rank(r) for r in [0.56, 0.84]},
            estimate160_s=sum(v["total_wall_s"] for v in out[:8]) / 8 * 160 * 1.2,
        )
        print(record)
        bind(lock, record)
