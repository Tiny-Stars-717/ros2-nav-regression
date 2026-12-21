from client import Client, rclpy, IsolationError
from stack import stack
from pathlib import Path
import sys, time


def episode(mode, standby=False):
    d = Path("runs") / mode
    if (d / "events.jsonl").exists():
        d = d.with_name(f"{mode}-{time.time_ns()}")
    print("Episode:", d, flush=True)
    with stack(
        d,
        fault=mode in ("gap", "recovery"),
        gui="--gui" in sys.argv,
        bag=True,
        tf_tolerance=1.0 if mode == "gap" else 1.4,
    ):
        rclpy.init()
        c = Client(evaluate=False)
        try:
            if standby:
                c.wait(d)
                assert c.call("query").ahead == 0
                print("Fresh session ready, no replay", c.session)
                return
            goals = (
                {"A": (-0.64, 1.15), "B": (1.8, 1.05), "C": (1.4, 1.11)}
                if mode == "fifo"
                else {"nav": (1.55, 0.88)}
            )
            import yaml

            if "--mission" in sys.argv:
                if mode != "single":
                    raise ValueError("Use single for YAML missions")
                record = yaml.safe_load(
                    Path(sys.argv[sys.argv.index("--mission") + 1]).read_text()
                )
                goals = {record["run_id"]: (*record["goal"], record["timeout_s"])}
            (d / "mission.yaml").write_text(
                yaml.safe_dump({k: list(v) for k, v in goals.items()})
            )
            c.execute(goals, d, mode == "fifo")
        finally:
            if rclpy.ok():
                c.close()
            rclpy.try_shutdown()


def demo(mode):
    try:
        episode(mode)
    except IsolationError:
        episode(mode, standby=True)
        raise


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in {"fifo", "gap", "recovery", "single"}:
        raise SystemExit("demo.py fifo|single|gap|recovery [--gui]")
    demo(sys.argv[1])
