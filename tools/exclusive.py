"""A kernel-managed single-instance lease, also shared by clean checkouts."""
from contextlib import contextmanager
import socket
@contextmanager
def simulator_lease():
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        try:s.bind(b'\0ros2-nav-regression.m1.simulator')
        except OSError as e:raise RuntimeError('Another M1 simulation is active') from e
        yield
