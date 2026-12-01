#!/usr/bin/env python3
"""Analyze a z-audit rosbag.

Usage: python3 analyze_z_audit.py <run_dir_or_bag_dir>

The run directory produced by record_z_audit.sh contains bag/.  This script
reads only the z-chain topics and writes:

  z_audit.csv          one row per local/global path sample
  z_audit_summary.txt  min/max/mean of the key z errors
"""
import csv
import json
import math
import os
import sys

import numpy as np

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except Exception as exc:  # pragma: no cover
    print(f"ROS bag libraries unavailable: {exc}")
    sys.exit(2)

TOPICS = [
    "/global_path", "/local_path", "/planning/bspline",
    "/loc/robo/odom", "/lio/robo/odom", "/tf",
]


def bag_dir(path):
    if os.path.isdir(os.path.join(path, "bag")):
        return os.path.join(path, "bag")
    return path


def q_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def nearest(series, t, max_dt=0.5):
    if not series:
        return None
    item = min(series, key=lambda s: abs(s[0] - t))
    return item if abs(item[0] - t) <= max_dt else None


def point_z_at_xy(points, x, y):
    if not points:
        return None
    return min(points, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)


def stats(values):
    values = [v for v in values if v is not None and math.isfinite(v)]
    if not values:
        return "n=0"
    a = np.asarray(values, dtype=float)
    return f"n={len(a)} mean={a.mean():+.3f} min={a.min():+.3f} max={a.max():+.3f} absmax={np.abs(a).max():.3f}"


def main():
    if len(sys.argv) < 2:
        print("usage: analyze_z_audit.py <run_dir_or_bag_dir>")
        return 2
    run = os.path.abspath(sys.argv[1])
    bag = bag_dir(run)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    glob, loc, lio, tf_mw, local, bs = [], [], [], [], [], []
    t0 = None
    while reader.has_next():
        topic, data, t = reader.read_next()
        if t0 is None:
            t0 = t
        rel = (t - t0) / 1e9
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == "/global_path":
            pts = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses]
            glob.append((rel, msg.header.frame_id, pts))
        elif topic == "/local_path":
            pts = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses]
            local.append((rel, msg.header.frame_id, pts))
        elif topic == "/planning/bspline":
            pts = [(p.x, p.y, p.z) for p in msg.pos_pts]
            bs.append((rel, pts))
        elif topic == "/loc/robo/odom":
            p = msg.pose.pose.position
            loc.append((rel, p.x, p.y, p.z))
        elif topic == "/lio/robo/odom":
            p = msg.pose.pose.position
            lio.append((rel, p.x, p.y, p.z))
        elif topic == "/tf":
            for tr in msg.transforms:
                if tr.header.frame_id == "map" and tr.child_frame_id == "world":
                    t = tr.transform.translation
                    tf_mw.append((rel, (t.x, t.y, t.z), q_to_matrix(tr.transform.rotation)))

    rows = []
    for t, frame, pts in glob:
        if not pts:
            continue
        lo = nearest(loc, t)
        li = nearest(lio, t)
        tf = nearest(tf_mw, t)
        ref_xy = (lo[1], lo[2]) if lo else ((li[1], li[2]) if li else (pts[0][0], pts[0][1]))
        gp = point_z_at_xy(pts, ref_xy[0], ref_xy[1])
        lio_in_map_z = None
        if li and tf:
            p = np.asarray([li[1], li[2], li[3]], dtype=float)
            lio_in_map_z = float((tf[2] @ p + np.asarray(tf[1], dtype=float))[2])
        rows.append({"kind": "global", "t": t, "global_frame": frame,
                     "global_z": gp[2] if gp else None,
                     "loc_z": lo[3] if lo else None,
                     "lio_z": li[3] if li else None,
                     "tf_map_world_z": tf[1][2] if tf else None,
                     "lio_in_map_z": lio_in_map_z})

    for t, frame, pts in local:
        if not pts:
            continue
        lo = nearest(loc, t)
        li = nearest(lio, t)
        b = nearest(bs, t)
        bs_start = b[1][0][2] if b and b[1] else None
        bs_end = b[1][-1][2] if b and b[1] else None
        rows.append({"kind": "local", "t": t, "local_frame": frame,
                     "local_start_z": pts[0][2], "local_end_z": pts[-1][2],
                     "loc_z": lo[3] if lo else None,
                     "lio_z": li[3] if li else None,
                     "bs_start_z": bs_start, "bs_end_z": bs_end})

    out_csv = os.path.join(run, "z_audit.csv")
    fields = ["kind", "t", "global_frame", "global_z", "local_frame",
              "local_start_z", "local_end_z", "bs_start_z", "bs_end_z",
              "loc_z", "lio_z", "tf_map_world_z", "lio_in_map_z"]
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    global_rows = [r for r in rows if r["kind"] == "global"]
    local_rows = [r for r in rows if r["kind"] == "local"]
    e_global_loc = [r["global_z"] - r["loc_z"] for r in global_rows if r["global_z"] is not None and r["loc_z"] is not None]
    e_global_lio = [r["global_z"] - r["lio_in_map_z"] for r in global_rows if r["global_z"] is not None and r["lio_in_map_z"] is not None]
    e_tf = [r["loc_z"] - r["lio_in_map_z"] for r in global_rows if r["loc_z"] is not None and r["lio_in_map_z"] is not None]
    e_bs_start = [r["bs_start_z"] - r["lio_z"] for r in local_rows if r["bs_start_z"] is not None and r["lio_z"] is not None]
    e_local_start = [r["local_start_z"] - r["lio_z"] for r in local_rows if r["local_start_z"] is not None and r["lio_z"] is not None]
    e_bs_end = [r["bs_end_z"] - r["local_end_z"] for r in local_rows if r["bs_end_z"] is not None and r["local_end_z"] is not None]

    summary = os.path.join(run, "z_audit_summary.txt")
    with open(summary, "w", encoding="utf-8") as f:
        f.write(f"run={run}\n")
        f.write(f"bag={bag}\n")
        f.write(f"topics={types}\n")
        f.write(f"global_msgs={len(glob)} local_msgs={len(local)} bs_msgs={len(bs)} "
                f"loc_msgs={len(loc)} lio_msgs={len(lio)} tf_map_world={len(tf_mw)}\n\n")
        f.write("e_global_loc = global_path.z - loc/robo/odom.z\n  " + stats(e_global_loc) + "\n")
        f.write("e_global_lio = global_path.z - (T_map_world * lio/robo/odom).z\n  " + stats(e_global_lio) + "\n")
        f.write("e_tf         = loc/robo/odom.z - (T_map_world * lio/robo/odom).z\n  " + stats(e_tf) + "\n")
        f.write("e_local_start= local_path.first.z - lio/robo/odom.z\n  " + stats(e_local_start) + "\n")
        f.write("e_bs_start   = bspline.first.z - lio/robo/odom.z\n  " + stats(e_bs_start) + "\n")
        f.write("e_bs_end     = bspline.last.z - local_path.last.z\n  " + stats(e_bs_end) + "\n\n")
        bad = [r for r in local_rows if r["local_end_z"] is not None and r["loc_z"] is not None and r["local_end_z"] - r["loc_z"] > 0.3]
        f.write(f"local_end_above_loc>0.3m: {len(bad)} / {len(local_rows)}\n")
        f.write("\nInterpretation:\n")
        f.write("- e_global_loc large on flat ground: global path z / loc odom / path_z_offset.\n")
        f.write("- e_global_lio and loc disagree: map->world TF or loc/lio mismatch.\n")
        f.write("- e_bs_start grows on stairs: local planning start z is inherited from the old trajectory.\n")
        f.write("- local_end above loc: local target is on another floor / body_height or path offset is wrong.\n")

    print(open(summary, encoding="utf-8").read())


if __name__ == "__main__":
    sys.exit(main())
