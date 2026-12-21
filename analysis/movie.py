"""Render an annotated planar telemetry replay. No synthetic movement."""

from pathlib import Path
from functools import lru_cache
import subprocess as sp
import math
import json
import pandas as pd
import numpy as np
from PIL import Image, ImageFont, ImageDraw

out = Path(__import__("os").environ.get("NAV_REPORT", "reports"))
ink = "#10273B"
full = (out / "cart.csv").exists()
muted = "#526B80"
teal = "#08796B"
blue = "#1759A2"
orange = "#AE4C16"


@lru_cache(None)
def font(size, bold):
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if bold else "Regular")
        + ".ttc",
        size,
        index=2,
    )


def write(p, text, size=20, color=ink, bold=False):
    draw.text(p, str(text), fill=color, font=font(size, bold), anchor="lm")


def xy(left, x, y):
    return left + 285 + x * 69, 367 - y * 69


def panel(
    left,
    letter,
    label,
    color,
    trace,
    goal,
    elapsed,
    status="",
    gap=False,
    door=False,
    cart=None,
    start=None,
):
    draw.rounded_rectangle((left, 152, left + 570, 586), 16, "white")
    write((left + 25, 190), letter, 26, color, True)
    write((left + 88, 190), label, 19, muted)
    write((left + 449, 190), f"{elapsed:05.2f} s", 20, ink, True)
    layout = (
        walls[:4] + [(0, 1.25, 0.2, 1.5), (0, -1.25, 0.2, 1.5)] + walls[5:]
        if door
        else walls
    )
    for x, y, w, h in layout:
        draw.rectangle(
            [xy(left, x - w / 2, y + h / 2), xy(left, x + w / 2, y - h / 2)],
            fill="#B8C9D6",
        )
    tx, ty = xy(left, *goal)
    draw.ellipse((tx - 17, ty - 17, tx + 17, ty + 17), outline=color, width=2)
    draw.ellipse((tx - 4, ty - 4, tx + 4, ty + 4), fill=color)
    t = (start if start is not None else trace.stamp.iloc[0]) + elapsed
    if cart is not None:
        cx, cy = xy(
            left, np.interp(t, cart.stamp, cart.x), np.interp(t, cart.stamp, cart.y)
        )
        draw.rectangle(
            [cx - 8, cy - 8, cx + 8, cy + 8], fill="#bc2954", outline="white", width=1
        )
    pts = [xy(left, r.x, r.y) for r in trace[trace.stamp <= t].itertuples()]
    if len(pts) > 1:
        draw.line(pts, color, width=5, joint="curve")
    px, py, theta = [np.interp(t, trace.stamp, trace[k]) for k in ["x", "y", "yaw"]]
    u, v = xy(left, px, py)
    draw.ellipse((u - 16, v - 16, u + 16, v + 16), fill=color, outline="white", width=2)
    draw.polygon(
        [
            (u + 11 * math.cos(theta + a), v - 11 * math.sin(theta + a))
            for a in [0, 2.4, -2.4]
        ],
        fill="white",
    )
    write((left + 24, 553), status or "导航中", 20, color, True)
    write(
        (left + 352, 553),
        "激光转发暂停"
        if gap
        else f"目标距离  {math.hypot(px - goal[0], py - goal[1]):.2f} m",
        18,
        orange if gap else muted,
    )


def page(number, title, caption):
    global image, draw
    image = Image.new("RGB", (1280, 720), "#EFF4F7")
    draw = ImageDraw.Draw(image)
    write(
        (53, 40),
        "AMR    /    ROS 2 JAZZY     +     NAV2                                      M1     •     GAZEBO   轨迹回放".replace(
            "M1", "M3" if full else "M1"
        ),
        18,
        muted,
        True,
    )
    write((53, 101), title, 34, ink, True)
    write((1130, 102), number + (" / 05" if full else " / 03"), 22, muted, True)
    write((54, 634), caption, 22, ink, True)
    write(
        (54, 679),
        "轨迹来自仿真世界真值  ·  同步至任务受理时刻  ·  圆环表示目标  ·  时间为仿真秒",
        17,
        muted,
    )


walls = [
    (0, 2, 6.2, 0.1),
    (0, -2, 6.2, 0.1),
    (3, 0, 0.1, 4),
    (-3, 0, 0.1, 4),
    (0, 0, 1.5, 0.90),
    (-2.83, 1.4, 0.22, 0.42),
    (2.7, -1.5, 0.5, 0.3),
]


def main():
    df = pd.read_csv(out / "episodes.csv")
    traj = pd.read_csv(out / "traces.csv")
    folder = Path("reports/m1r") if full else out
    if full:
        carts = pd.read_csv(out / "cart.csv")
    fifo = pd.read_csv(folder / "fifo.csv")
    events = pd.read_csv(folder / "fifo_events.csv")
    t0 = events[events.state == "ACTIVE"].sim.min()
    fifo = fifo[fifo.stamp >= t0]
    fps = 15
    cmd = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1280x720",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "2",
        "-preset",
        "veryfast",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / ("M3.mp4" if full else "M1.mp4")),
    ]
    with sp.Popen(cmd, stdin=sp.PIPE) as proc:
        for number, sc, seconds in (
            [
                ("01", "S1", 10),
                ("02", "S2", 10),
                ("03", "S3", 15),
                ("04", "S4", 10),
                ("05", "FIFO", 14),
            ]
            if full
            else [
                ("01", "S1", 13),
                ("02", "S4", 10),
                ("03", "FIFO", 14),
            ]
        ):
            block = df[(df.seed == 100) & (df.scenario == sc)].sort_values("variant")
            if sc == "S4":
                begin = (
                    block["blackout_start_s"].iloc[0]
                    if "blackout_start_s" in block
                    else 3.0
                )
                end = (
                    block["blackout_end_s"].iloc[0]
                    if "blackout_end_s" in block
                    else 4.0
                )
            for frame in range(seconds * fps):
                t = frame / fps
                if sc == "FIFO":
                    page(
                        number,
                        "任务队列    /    撤销执行中的 B，再派发 C",
                        "B 的重复提交已去重。收到取消终态后，调度器才允许 C 启动。",
                    )
                    now = t0 + t
                    past = events[events.sim <= now]
                    active = past[past.state == "ACTIVE"].iloc[-1].id
                    panel(
                        48,
                        "AMR",
                        "单车任务演示",
                        teal,
                        fifo,
                        {"A": (-0.64, 1.15), "B": (1.8, 1.05), "C": (1.4, 1.11)}[
                            active
                        ],
                        min(t, events.sim.max() - t0),
                        "流程结束"
                        if now >= events.sim.max()
                        else "当前任务  " + active,
                    )
                    write((690, 202), "FIFO    /    任务状态", 25, ink, True)
                    for j, name in enumerate("ABC"):
                        e = past[past.id == name].iloc[-1]
                        st = {
                            "WAIT_READY": "检查就绪",
                            "QUEUED": "排队",
                            "SENDING": "发送中",
                            "ACTIVE": "导航中",
                            "CANCELING": "等待取消",
                            "FINISHED": {
                                "SUCCEEDED": "已到达",
                                "CANCELED": "已取消",
                            }.get(e.result, "结束"),
                        }[e.state]
                        yy = 290 + j * 100
                        draw.rounded_rectangle(
                            (685, yy - 34, 1215, yy + 34), 10, "white"
                        )
                        write(
                            (714, yy),
                            name + "    " + ["收货区", "拣选区", "交接区"][j],
                            22,
                            ink,
                            True,
                        )
                        write(
                            (1055, yy), st, 20, orange if st == "已取消" else teal, True
                        )
                else:
                    gap = sc == "S4"
                    rate = 1 if full else (1.1 if gap else 1.42)
                    page(
                        number,
                        sc
                        + "    /    "
                        + {
                            "S1": "双通道静态导航",
                            "S2": "通过 1 米窄门",
                            "S3": "移动障碍物横穿",
                            "S4": "激光断流与导航响应",
                        }[sc]
                        + "     ·     种子 100",
                        f"任务第 {begin:g} 至 {end:g} 秒停止转发激光。任务终止后，画面停在终点。"
                        if gap
                        else "红色方块是横穿小车。轨迹取自独立里程计，任务受理后第 2 秒开始横穿。"
                        if sc == "S3"
                        else "两组共用起终点和地图。即使 Nav2 返回成功，仍需核对真值误差。",
                    )
                    for i, r in enumerate(block.itertuples()):
                        z = traj[
                            (traj.trace_id == r.trace_id)
                            & (traj.stamp >= r.start)
                            & (traj.stamp <= r.end)
                        ]
                        state = (
                            "通过"
                            if r.status == "success"
                            else {"POSE_ERROR": "终点超差", "ABORTED": "导航中止"}.get(
                                r.reason, r.reason
                            )
                        )
                        panel(
                            [48, 660][i],
                            r.variant,
                            f"膨胀半径  {r.radius:.2f} m",
                            [blue, orange][i],
                            z,
                            (r.gx, r.gy),
                            min(t / rate, r.sim_s),
                            state if t / rate >= r.sim_s else "",
                            gap and begin <= t / rate < end,
                            door=sc == "S2",
                            cart=carts[carts.trace_id == r.trace_id]
                            if sc == "S3"
                            else None,
                            start=r.start,
                        )
                proc.stdin.write(image.tobytes())
    assert proc.returncode == 0


if __name__ == "__main__":
    main()
