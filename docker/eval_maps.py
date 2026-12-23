"""Evaluate TSDF / ESDF dumps of vdbblox_eval or vbx_dump against a ground-truth point cloud.

usage: eval_maps.py GT.ply PREFIX VOXEL TRUNC MIN_WEIGHT [LABEL]
Prints, for one map:
  tsdf     | |sdf| - distance to the nearest GT point |, voxels with |sdf| < trunc
  surface  zero crossings between neighbouring voxels (= marching-cubes vertices) -> GT, and the
           share of GT points with a crossing closer than one voxel (GT within 0.5 m of the map)
  esdf_gt  | esdf - distance to the nearest GT point | for free voxels with esdf in (0, 2) m
  esdf_edt | esdf - exact distance to the nearest occupied voxel of the same map |, same voxels
Points farther than 0.5 m from the GT are counted apart (GT holes, reflections), for every method.
"""
import sys

import numpy as np
from scipy.spatial import cKDTree

TYPES = {"float": "<f4", "float32": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1", "int": "<i4", "uint": "<u4"}


def kdtree(points):
    # The sliding-midpoint rule: the default median split is very slow on regular grids of points.
    return cKDTree(points, balanced_tree=False, compact_nodes=False)


def read_ply(path):
    with open(path, "rb") as f:
        fields, count, inside, fmt = [], 0, False, ""
        while True:
            line = f.readline().decode("ascii", "replace").split()
            if line[0] == "format":
                fmt = line[1]
            elif line[0] == "element":
                inside = line[1] == "vertex"
                if inside:
                    count = int(line[2])
            elif line[0] == "property" and inside:
                fields.append((line[2], TYPES[line[1]]))
            elif line[0] == "end_header":
                break
        if fmt == "ascii":
            data = np.loadtxt(f, max_rows=count, usecols=(0, 1, 2))
            pts = data
        else:
            data = np.frombuffer(f.read(np.dtype(fields).itemsize * count), dtype=np.dtype(fields))
            pts = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    return pts[np.isfinite(pts).all(1)]


def stats(err):
    if len(err) == 0:
        return "n=0"
    return "n=%d rmse_cm=%.2f mae_cm=%.2f median_cm=%.2f" % (
        len(err), 100 * np.sqrt(np.mean(err ** 2)), 100 * np.mean(np.abs(err)), 100 * np.median(np.abs(err)))


def crossings(vox, voxel, origin):
    idx = np.round((vox[:, :3] - origin) / voxel).astype(np.int64)
    idx -= idx.min(0)
    dims = idx.max(0) + 2
    key = np.ravel_multi_index(idx.T, dims)
    order = np.argsort(key)
    key, sdf, pos = key[order], vox[order, 3], vox[order, :3]
    out = []
    for axis, step in enumerate((dims[1] * dims[2], dims[2], 1)):
        j = np.minimum(np.searchsorted(key, key + step), len(key) - 1)
        ok = (key[j] == key + step) & ((sdf < 0) != (sdf[j] < 0))
        a, b = np.abs(sdf[ok]), np.abs(sdf[j[ok]])
        p = pos[ok].copy()
        p[:, axis] += voxel * a / np.maximum(a + b, 1e-9)
        out.append(p)
    return np.concatenate(out)


def main():
    gt_path, prefix, voxel, trunc, min_w = sys.argv[1], sys.argv[2], *map(float, sys.argv[3:6])
    label = sys.argv[6] if len(sys.argv) > 6 else prefix
    gt = read_ply(gt_path)
    tree = kdtree(gt)
    tsdf = np.fromfile(prefix + "_tsdf.bin", "<f4").reshape(-1, 5).astype(np.float64)
    bad = ~np.isfinite(tsdf).all(1)
    print("[%s] tsdf voxels=%d not_a_number=%d (%.2f%%), dropped below" % (label, len(tsdf), bad.sum(), 100 * bad.mean()))
    tsdf = tsdf[~bad]
    tsdf = tsdf[tsdf[:, 4] >= min_w]
    if len(tsdf):
        band = tsdf[np.abs(tsdf[:, 3]) < trunc * 0.999]
        dist = tree.query(band[:, :3])[0]
        near = dist < 0.5
        print("[%s] tsdf (w>=%g) %s far=%.2f%%" % (label, min_w, stats(np.abs(band[near, 3]) - dist[near]), 100 * (1 - near.mean())))
        sys.stdout.flush()
        surf = crossings(tsdf, voxel, tsdf[0, :3])
        dist = tree.query(surf)[0]
        near = dist < 0.5
        cover = kdtree(surf).query(gt[:: max(1, len(gt) // 400000)], distance_upper_bound=0.5)[0]
        print("[%s] surface (w>=%g) %s far=%.2f%% gt_within_voxel=%.2f%%" % (
            label, min_w, stats(dist[near]), 100 * (1 - near.mean()), 100 * np.mean(cover < voxel)))
    esdf = np.fromfile(prefix + "_esdf.bin", "<f4").reshape(-1, 5).astype(np.float64)
    if len(esdf):
        occ = esdf[esdf[:, 4] > 0.5]
        free = esdf[(esdf[:, 4] < 0.5) & (esdf[:, 3] > 0) & (esdf[:, 3] < 1.99)]
        print("[%s] esdf voxels=%d occupied=%d free(0,2m)=%d" % (label, len(esdf), len(occ), len(free)))
        if len(occ) and len(free):
            print("[%s] esdf_gt %s" % (label, stats(free[:, 3] - tree.query(free[:, :3])[0])))
            print("[%s] esdf_edt %s" % (label, stats(free[:, 3] - kdtree(occ[:, :3]).query(free[:, :3])[0])))


if __name__ == "__main__":
    main()
