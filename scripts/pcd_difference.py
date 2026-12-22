#!/usr/bin/env python3
"""
Point cloud difference A - B: keep the points of A that have no point of B
within --dist (nearest-neighbour search, k-d tree). Used to compare two maps,
e.g. a map without and with dynamic object removal:

  python3 scripts/pcd_difference.py \
      data/yako_livox_005_no_removal/latest/global.pcd \
      data/yako_livox_005_removal/latest/global.pcd \
      data/diff_no_removal_minus_removal.pcd --dist 0.10

Two maps from separate runs never have identical point positions (slightly
different trajectories), so an exact subtraction would keep almost
everything; --dist should be about 1-2x the voxel size of the maps.

Optional --check C: report how many of the remaining points are close to C
(e.g. global_dynamic_removed.pcd, the points the filter reported as removed).

Needs open3d (reads PCL binary_compressed PCDs) and scipy.
"""

import argparse

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def load(path):
    pts = np.asarray(o3d.io.read_point_cloud(path).points)
    if pts.size == 0:
        raise SystemExit(f"no points in {path}")
    return pts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("a", help="cloud A (points are kept from this one)")
    ap.add_argument("b", help="cloud B (subtracted)")
    ap.add_argument("out", help="output PCD: points of A farther than --dist from B")
    ap.add_argument("--dist", type=float, default=0.10, help="distance threshold [m] (default 0.10)")
    ap.add_argument("--check", help="optional cloud C: share of the result that lies near C")
    args = ap.parse_args()

    a, b = load(args.a), load(args.b)
    d, _ = cKDTree(b).query(a, k=1, distance_upper_bound=args.dist, workers=-1)
    keep = ~np.isfinite(d)  # no neighbour within dist
    diff = a[keep]

    print(f"A: {len(a):,} points  {args.a}")
    print(f"B: {len(b):,} points  {args.b}")
    print(f"A - B (no point of B within {args.dist} m): {len(diff):,} points ({100.0 * len(diff) / len(a):.2f} % of A)")

    out = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(diff))
    o3d.io.write_point_cloud(args.out, out, write_ascii=False)
    print(f"written: {args.out}")

    if args.check and len(diff):
        c = load(args.check)
        dc, _ = cKDTree(c).query(diff, k=1, distance_upper_bound=args.dist, workers=-1)
        near = np.isfinite(dc).sum()
        print(f"of these, {near:,} ({100.0 * near / len(diff):.1f} %) are within {args.dist} m of {args.check}")


if __name__ == "__main__":
    main()
