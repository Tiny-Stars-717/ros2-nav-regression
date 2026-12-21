"""A* in the fixed occupancy grid. Eight-neighbor edges, no corner cutting."""

import heapq
import math
from functools import lru_cache
from PIL import Image
import numpy as np
from scipy.ndimage import distance_transform_edt


@lru_cache(maxsize=4)
def grid(path):
    return distance_transform_edt(np.array(Image.open(path)) > 240) * 0.05 > 0.22


def astar(path, x, y, gx, gy):
    free = grid(path)

    def pixel(x, y):
        return int((2.5 - y) / 0.05), int((x + 3.5) / 0.05)

    start, goal = pixel(x, y), pixel(gx, gy)

    def valid(i, j):
        return 0 <= i < len(free) and 0 <= j < free.shape[1] and free[i, j]

    if not valid(*start) or not valid(*goal):
        raise ValueError("occupied endpoint")
    todo = [(0.0, 0.0, start)]
    dist = {start: 0.0}
    while todo:
        _, cost, (i, j) = heapq.heappop(todo)
        if cost > dist[i, j]:
            continue
        if (i, j) == goal:
            return cost * 0.05
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                nxt = i + di, j + dj
                if not (valid(*nxt) and valid(i + di, j) and valid(i, j + dj)):
                    continue
                alt = cost + math.hypot(di, dj)
                if alt < dist.get(nxt, math.inf):
                    dist[nxt] = alt
                    heapq.heappush(todo, (alt + math.dist(nxt, goal), alt, nxt))
    raise ValueError("no path")
