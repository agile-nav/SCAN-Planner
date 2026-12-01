#!/usr/bin/env python3
"""Probe freshness/gaps of the map->world reference TF.

Mirrors the planner's own freshness rule (fsm.reference_tf_max_age = 0.3 s):
age = now - transform.header.stamp.  Any sample with age > max_age makes
lookupTransformToWorld() fail for one FSM tick, which invalidates the task
target and resets the arrival debounce.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
MAX_AGE = 0.3


class Probe(Node):
    def __init__(self):
        super().__init__("tf_age_probe")
        qos = QoSProfile(depth=200, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(TFMessage, "/tf", self.cb, qos)
        self.samples = []  # (recv_time, stamp, age)
        self.any_tf = []   # recv times of any /tf message

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        self.any_tf.append(now)
        for t in msg.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "world":
                stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                self.samples.append((now, stamp, now - stamp))


def main():
    rclpy.init()
    p = Probe()
    t0 = time.time()
    while time.time() - t0 < DURATION:
        rclpy.spin_once(p, timeout_sec=0.1)

    s = p.samples
    print(f"duration={DURATION:.0f}s  map->world samples={len(s)}  any_tf_msgs={len(p.any_tf)}")
    if s:
        ages = sorted(x[2] for x in s)
        n = len(ages)
        print(f"age(s): min={ages[0]:+.3f} p50={ages[n//2]:+.3f} p95={ages[int(n*0.95)]:+.3f} max={ages[-1]:+.3f}")
        over = sum(1 for a in ages if a > MAX_AGE or a < -MAX_AGE)
        print(f"samples with |age|>{MAX_AGE}s: {over} ({100.0*over/n:.1f}%)")
        # receive gaps
        recv = [x[0] for x in s]
        gaps = [recv[i + 1] - recv[i] for i in range(len(recv) - 1)]
        if gaps:
            g = sorted(gaps)
            print(f"recv gap(s): p50={g[len(g)//2]:.3f} p95={g[int(len(g)*0.95)]:.3f} max={g[-1]:.3f}")
            print(f"gaps > 0.3s: {sum(1 for x in gaps if x > 0.3)}  > 0.5s: {sum(1 for x in gaps if x > 0.5)}")
        # worst 5 ages
        worst = sorted(s, key=lambda x: x[2])[-5:]
        print("worst 5 (recv, stamp, age):")
        for r, st, a in worst:
            print(f"  {r:.3f} {st:.3f} age={a:+.3f}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
