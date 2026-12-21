"""Validate ROS logs against the recorded MCAPs, then strip local paths."""

import csv, json, math, shutil, hashlib
from pathlib import Path
import yaml, numpy as np, pandas as pd
import rosbag2_py as rb
from sensor_msgs.msg import LaserScan
from rclpy.serialization import deserialize_message

out = Path("reports")
out.mkdir(exist_ok=True)


def replay(d, r):
    meta = yaml.safe_load((d / "bag/metadata.yaml").read_text())[
        "rosbag2_bagfile_information"
    ]
    counts = {
        a["topic_metadata"]["name"]: a["message_count"]
        for a in meta["topics_with_message_count"]
    }
    for k in [
        "/scan",
        "/scan_raw",
        "/tf",
        "/tf_static",
        "/clock",
        "/truth",
        "/odom",
        "/cmd_vel",
        "/bumper",
        "/tasks/events",
    ]:
        assert counts[k] > 0, (d, k)
    reader = rb.SequentialReader()
    reader.open(
        rb.StorageOptions(uri=str(d / "bag"), storage_id="mcap"),
        rb.ConverterOptions("", ""),
    )
    reader.set_filter(rb.StorageFilter(topics=["/scan", "/scan_raw"]))
    frames = {"/scan": {}, "/scan_raw": {}}
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        msg = deserialize_message(payload, LaserScan)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        frames[topic][stamp] = hashlib.sha256(payload).digest()
    raw, forward = frames["/scan_raw"], frames["/scan"]
    start = round(r["start"] * 1e9)
    begin = start + round(r.get("blackout_start_s", 3.0) * 1e9)
    finish = start + round(r.get("blackout_end_s", 4.0) * 1e9)
    mask = lambda t: begin <= t < finish
    active = [t for t in raw if start <= t <= round(r["end"] * 1e9)]
    assert active
    for t in active:
        if mask(t) and r["scenario"] == "S4":
            assert t not in forward, (d, t)
        else:
            assert raw[t] == forward.get(t), (d, t)
    return dict(
        raw_bag=sum(mask(t) for t in raw),
        scan_bag=sum(mask(t) for t in forward),
        checked_frames=len(active),
    )


def export(root=Path("runs/formal")):
    rows = []
    traces = []
    events = []
    scans = []
    params = {}
    carts = []
    expected = json.loads((root / "manifest.json").read_text())
    assert len({r["run_id"] for r in expected}) == len(expected)
    by_id = {r["run_id"]: r for r in expected}
    for p in sorted(root.glob("*/*/result.json")):
        r = json.loads(p.read_text())
        d = p.parent
        rows.append(r)
        if not r["valid"]:
            continue
        if "build_hash" in r:
            assert all(r[k] == v for k, v in by_id[r["run_id"]].items())
            assert (
                json.loads((d / "complete.json").read_text())["result_hash"]
                == hashlib.sha256(p.read_bytes()).hexdigest()
            )
            # M3.0 archived S2 runs used aisle.* before per-map filenames.
            settings = json.loads((d / "settings.json").read_text())
            stem = settings.get("map_id", "aisle")
            if "map_id" in settings:
                assert stem == r["world"]
                for key in ("blackout_start_s", "blackout_end_s"):
                    if key in r:
                        assert settings[key] == r[key]
            for key, name in [
                ("map_hash", f"{stem}.pgm"),
                ("world_hash", f"{stem}.sdf"),
            ]:
                assert r[key] == hashlib.sha256((d / name).read_bytes()).hexdigest()
            if r["scenario"] == "S3":
                cart = pd.read_csv(d / "cart.csv")
                assert cart.stamp.is_monotonic_increasing
                r["actual_cart_start_y"] = cart.y.iloc[0]
                r["actual_cart_end_y"] = cart.y.iloc[-1]
                moved = cart[(cart.y - r["cart_y"]).abs() > 0.002]
                r["actual_trigger_s"] = (
                    moved.stamp.iloc[0] - r["start"] if len(moved) else None
                )
                carts.append(cart.assign(trace_id=r["trace_id"]))
            assert (
                r["build_hash"]
                == hashlib.sha256((root / "build.json").read_bytes()).hexdigest()
            )
            assert r["task_id"] == r["run_id"] and (d / "covered").exists()
            assert all(
                r[k] == v for k, v in json.loads((d / "input.json").read_text()).items()
            )
            ev = list(map(json.loads, (d / "events.jsonl").read_text().splitlines()))
            assert [e["seq"] for e in ev] == list(range(1, len(ev) + 1))
            assert all(b["previous"] == a["state"] for a, b in zip(ev, ev[1:]))
            assert ev[-1]["result"] == r["action_result"]
            assert sum(e["state"] == "FINISHED" for e in ev) == 1
            send = next(e for e in ev if e["state"] == "SENDING")
            active = next((e for e in ev if e["state"] == "ACTIVE"), None)
            r["accept_wall_s"] = active["steady"] - send["steady"] if active else None
            if r["scenario"] == "S4":
                post = pd.read_csv(d / "scans.csv")
                post = post[
                    (post.stamp >= round(r["start"] + r.get("blackout_end_s", 4.0), 9))
                    & (post.forward == 1)
                ]
                if len(post):
                    r["first_scan_s"] = post.iloc[0].stamp
                if len(post) >= 3:
                    r["healthy_scan_s"] = post.iloc[2].stamp
        assert (
            r["config_hash"]
            == hashlib.sha256((d / "nav.yaml").read_bytes()).hexdigest()
        )
        assert (
            r["manifest_hash"]
            == hashlib.sha256((root / "manifest.json").read_bytes()).hexdigest()
        )
        par = yaml.safe_load((d / "nav.yaml").read_text())
        radius = par["local_costmap"]["local_costmap"]["ros__parameters"][
            "inflation_layer"
        ].pop("inflation_radius")
        assert radius == r["radius"]
        key = (r["scenario"], r["seed"])
        assert params.setdefault(key, par) == par
        r.update(replay(d, r))
        assert (
            r["raw_bag"] == r["raw_window"]
            and r["scan_bag"] == r["raw_bag"] - r["drops"]
        )
        trace = pd.read_csv(d / "trace.csv")
        trace["trace_id"] = r["trace_id"]
        traces.append(trace)
        scans.append(pd.read_csv(d / "scans.csv").assign(trace_id=r["trace_id"]))
        events.extend(
            dict(trace_id=r["trace_id"], **json.loads(l))
            for l in (d / "events.jsonl").read_text().splitlines()
        )
        a = pd.read_csv(d / "online.csv").iloc[-1]
        assert (
            abs(a.path - r["path_m"]) < 0.09 and abs(a.error - r["goal_error_m"]) < 0.09
        ), (d, a)
        r["online_path_m"] = a.path
        r["online_error_m"] = a.error
        r["efficiency"] = (
            r["reference_m"] / max(r["reference_m"], r["path_m"])
            if r["status"] == "success"
            else 0.0
        )
    frame = pd.DataFrame(rows)
    assert not frame.duplicated(["run_id", "attempt"]).any()
    valid = frame[frame.valid]
    assert len(valid) == valid.run_id.nunique()
    if carts:
        pd.concat(carts).to_csv(out / "cart.csv", index=False)
    if (root / "door").exists():
        door = root / "door"
        if (door / "door.pgm").exists():
            for name in ["door.pgm", "door.yaml"]:
                shutil.copy(door / name, out / name)
        else:
            shutil.copy(door / "aisle.pgm", out / "door.pgm")
            (out / "door.yaml").write_text(
                (door / "aisle.yaml").read_text().replace("aisle.pgm", "door.pgm")
            )
    frame.to_csv(out / "attempts.csv", index=False)
    valid.to_csv(out / "episodes.csv", index=False)
    frame[~frame.valid].to_csv(out / "invalid.csv", index=False)
    pd.DataFrame(
        [r for r in expected if r["run_id"] not in set(valid.run_id)],
        columns=list(expected[0]),
    ).to_csv(out / "missing.csv", index=False)
    assert len(valid) == len(expected)
    assert valid.groupby(["scenario", "seed"]).variant.nunique().eq(2).all()
    assert valid.groupby("world").map_hash.nunique().eq(1).all()
    assert valid.commit.nunique() == 1 and valid.injection_ok.all()
    for name in ["aisle.pgm", "aisle.yaml"]:
        shutil.copy(root / name, out / name)
    pd.concat(traces).to_csv(out / "traces.csv", index=False)
    pd.concat(scans).to_csv(out / "scans.csv", index=False)
    pd.DataFrame(events).to_csv(out / "events.csv", index=False)
    shutil.copy(root / "manifest.json", out / "manifest.json")
    print(valid.groupby(["scenario", "variant", "status"]).size())


def calibration():
    rows = []
    for kind in ("safe", "impact"):
        for i in range(3):
            d = Path("runs") / f"{kind}{i}"
            tr = pd.read_csv(d / "trace.csv")
            c = pd.read_csv(d / "contact.csv")
            valid = c[c.valid == 1]
            assert bool(len(valid)) == (kind == "impact")
            a = tr.iloc[0]
            err = math.hypot(
                a.x - (-1.5 + i * 0.8 if kind == "safe" else 1.95 + i * 0.12),
                a.y - (1 if kind == "safe" else 0),
            )
            assert err < 0.01
            rows.append(
                dict(
                    case=d.name,
                    initial_error_m=err,
                    contacts=len(valid),
                    filtered=len(c) - len(valid),
                    first_hit_s=valid.stamp.min(),
                    first_body=valid.a.iloc[0] if len(valid) else "",
                )
            )
    pd.DataFrame(rows).to_csv(out / "contact_checks.csv", index=False)
    for name in ["dev", "dev-interrupted", "smoke"]:
        rows = [
            json.loads(p.read_text())
            for p in sorted((Path("runs") / name).glob("*/*/result.json"))
        ]
        if rows:
            pd.DataFrame(rows).to_csv(out / (name + ".csv"), index=False)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--batch", type=Path)
    parser.add_argument("--out", type=Path, default=out)
    parser.add_argument("--fifo", type=Path)
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    if args.batch:
        export(args.batch)
        for name in ["dev", "smoke"]:
            files = sorted((args.batch.parent / name).glob("*/*/result.json"))
            if files:
                pd.DataFrame([json.loads(p.read_text()) for p in files]).to_csv(
                    out / (name + ".csv"), index=False
                )
        if args.fifo:
            shutil.copy(args.fifo / "trace.csv", out / "fifo.csv")
            shutil.copy(args.fifo / "duplicate.txt", out / "duplicate.txt")
            ev = pd.read_json(args.fifo / "events.jsonl", lines=True)
            assert ev[ev.state == "SENDING"].id.tolist() == list("ABC")
            assert ev[ev.state == "FINISHED"].result.tolist() == [
                "SUCCEEDED",
                "CANCELED",
                "SUCCEEDED",
            ]
            ev.to_csv(out / "fifo_events.csv", index=False)
    else:
        calibration()
        export()
