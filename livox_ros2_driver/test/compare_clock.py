"""Compare native clock with explicit historical Python source, no ROS graph.

Usage: python3 compare_clock.py CLOCK_TRACE_EXECUTABLE HORIZON_TIME_BRIDGE_SOURCE
"""
import importlib.util
from importlib.machinery import SourceFileLoader
from pathlib import Path
import random
import subprocess
import sys

loader = SourceFileLoader('clock_reference', str(Path(sys.argv[2]).resolve()))
spec = importlib.util.spec_from_loader(loader.name, loader)
reference = importlib.util.module_from_spec(spec)
loader.exec_module(reference)
N = 10**9
rng = random.Random(20261119)
traces = []
ready = [(0, 100*N, 1000*N+100000000, 1000*N+100000000),
         (1, 100*N+100000000, 1000*N+110000000, 1000*N+110000000),
         (0, 101*N, 1001*N+100000000, 1001*N+100000000),
         (1, 101*N+100000000, 1001*N+110000000, 1001*N+110000000)]
# Explicit strict boundary checks and both-stream latch behavior.
for delta in (-500000001, -500000000, -1, 0, 1, 500000000, 500000001):
    traces.append(ready + [(1, ready[-1][1]+delta, 1001*N+120000000,
                            1001*N+120000000), (0, 101*N+200000000,
                            1001*N+300000000, 1001*N+300000000)])
for age in (-50000001, -50000000, 500000000, 500000001):
    source = 101*N+200000000
    ros = source+900*N+10000000+age
    traces.append(ready + [(0, source, ros, ros)])
for host_jump in (-250000001, -250000000, 250000000, 250000001):
    traces.append(ready + [(1, 101*N+200000000, 1001*N+210000000+host_jump,
                            1001*N+210000000)])
for source in (-1, 0):
    traces.append([(0, source, 1000*N, 1000*N), *ready])
# Warmup reset/ahead, stale peer, delayed recovery and reproducible jitter/bursts.
traces.append([(0, 100*N, 1000*N, 1000*N),
               (0, 102*N, 1002*N, 1002*N),
               (1, 102*N+10000000, 1002*N+10000000, 1002*N+10000000)])
traces.append(ready + [(0, 101100000000, 1001800000000, 1001800000000),
                       (0, 101900000000, 1001910000000, 1001910000000)])
traces += [[(0, 100*N, 1000*N, 1000*N), (1, 100*N, 1000*N+10000000, 1000*N+10000000),
            (0, N, 1000*N+100000000, 1000*N+100000000),
            (1, N+100000000, 1000*N+200000000, 1000*N+200000000),
            (0, 2*N+200000000, 1001*N+300000000, 1001*N+300000000)],
           [(1, 100*N, 1000*N, 1000*N), (1, 110*N, 1000*N+100000000, 1000*N+100000000),
            (0, 110*N+100000000, 1000*N+200000000, 1000*N+200000000),
            (0, 111*N+150000000, 1001*N+250000000, 1001*N+250000000),
            (1, 111*N+200000000, 1001*N+300000000, 1001*N+300000000)]]
for trial in range(100):
    samples = list(ready)
    sources = [101*N, 101*N+100000000]
    steady = 1001*N+110000000
    ros_delta = 0
    for i in range(100):
        stream = 0 if i % 20 == 0 else 1
        steady += rng.randint(0, 10000000)
        sources[stream] += rng.randint(1, 10000000)
        if i == 75:
            sources[stream] += rng.choice([-2*N, 2*N, 0])
            ros_delta += rng.choice([-N, 0, N])
        samples.append((stream, sources[stream], steady+ros_delta, steady))
    traces.append(samples)
commands, expected = [], []
for trace in traces:
    commands.append('-1 0 0 0')
    clock = reference.SensorClock()
    for stream, source, ros, steady in trace:
        commands.append(f'{stream} {source} {ros} {steady}')
        stamp = clock.observe(('cloud', 'imu')[stream], source, ros, steady)
        expected.append('\t'.join([str(stamp) if stamp is not None else 'null',
                                   str(clock.offset_ns) if clock.offset_ns is not None else 'null',
                                   str(clock.warmup_resets), clock.reason, clock.fault]))
result = subprocess.run([sys.argv[1]], input='\n'.join(commands)+'\n',
                        text=True, capture_output=True, check=True)
actual = result.stdout.splitlines()
assert len(actual) == len(expected)
for i, (left, right) in enumerate(zip(actual, expected)):
    assert left == right, (i, left, right)
print(f'{len(traces)} traces / {len(expected)} observations match the Python reference')
