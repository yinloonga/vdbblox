---
venue: IROS
year: 2023
repo: yinloonga__vdbblox
url: https://github.com/yinloonga/vdbblox
commit: "2930301"
paper: "VDBblox: Accurate and Efficient Distance Fields for Path Planning and Mesh Reconstruction"
languages: C++ (Python for keyboard control)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/ (vdbblox_ros.cmake, vdbblox_eval.cpp, patches/fixes.patch, run_demo.sh, run_map.sh, eval_maps.py, filter_bag.py, mai_to_bag.py, unindex_bag.py, entrypoint.sh, baselines/)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded Cow and Lady (data.bag 4.8 GB, whole sequence) with its ground truth; MaiCity 01 with the SHINE-Mapping ground truth, downloaded earlier"
demo: "the released node on the first 41 s of Cow and Lady, as shipped and with a global map, scored against the ground truth and an exact distance transform; the same with three small fixes for comparison"
run_command: "docker build -t osrr/yinloonga__vdbblox:demo . && docker run --rm -v <data>:/data -v <out>:/out osrr/yinloonga__vdbblox:demo"
result: partial
result_detail: "Demo FAIL. Builds and runs once a CMakeLists.txt is written (none was committed), but the paper is not public, so no table was compared. The two claims of the abstract, tested against voxblox, FIESTA, VDB-EDT and Voxfield on the same data, did not hold: the released mesh exporter gives 0 vertices on both datasets and 31-35 % of the TSDF voxels are NaN; with a 5 m range an ESDF update takes 819 ms (baselines 287-395 ms, on fewer voxels), with the shipped 0.5 m range 25 ms. With three small fixes MaiCity surface RMSE at 80 % coverage is 1.99 cm (voxblox 2.45, Voxfield 1.56); on Cow and Lady it stays behind both"
fixes: "CMakeLists.txt written; gcc 11, oneTBB 2021.10 and OpenVDB 10.0.1 built from source on focal, with OpenVDB's Boost minimum lowered from 1.73 to 1.71; packages.ros.org instead of snapshots.ros.org; evaluation node with lock-step input; optional patch (not in the main result) for the map offset in the weights, 0/0 weights and the marching-cubes corners"
image_size: "4.17 GB (+ 4.74 GB baselines image)"
build_minutes: 22
work_minutes: 170
date: "2026-12-23"
---

## Summary

VDBblox builds and runs on ROS 1 Noetic after one missing file is supplied: `.gitignore` excludes `*.txt`, so no `CMakeLists.txt`
was ever committed. The paper is closed access and no public copy was found (issue #2 asks for one), so **none of its numbers could
be compared**. Instead I tested the two comparative claims of the abstract on two of the README's datasets, against the four
methods in the Voxfield repository, with the same clouds, 5 cm voxels and 10 cm truncation:

- **"Higher accuracy" of the mesh: not reproduced with the released code.** The mesh is empty on both datasets. Three defects in the
  code were found and tested (below). With them fixed, MaiCity is better than voxblox and worse than Voxfield; Cow and Lady is
  worse than both at equal coverage.
- **"Less runtime" of the ESDF: not reproduced at a comparable range.** 819 ms per update with a 5 m range, against 287-395 ms. The
  shipped configuration (0.5 m around the camera) takes 25 ms, but updates a much smaller volume.
- **Memory:** in line with the abstract. TSDF grid 70 MB against 104 MB for voxblox's layer; peak process memory 0.4 GB (shipped and
  global) and 1.2 GB (5 m range), against 0.9-2.3 GB. Voxfield's README says that its voxels carry the fields of all four methods.

## Repository

- `vdbblox_ros/`: the node, `TSDFMap`, `ESDFMap`, configurations for Cow and Lady, MaiCity, Newer College, KITTI and MARSIM.
- `MARSIM/`: a copy of the simulator, also without its `CMakeLists.txt` files. Not built: no claim needed it.
- One branch (`pre_release`), two open issues (release of the code; access to the paper). In issue #2 the author says that the code was
  optimised after the paper and should be followed for the method, so it may differ from what the paper measured.

## Steps

1. Searched for the paper (OpenAlex, Semantic Scholar, arXiv, web): abstract only. The work was therefore capped at `partial`.
2. Wrote the criteria before the first run (00:24):
   - **C1**: surface RMSE of VDBblox below voxblox and Voxfield on both datasets, each at its own default mesh weight.
   - **C2**: mean ESDF update time below all four baselines on Cow and Lady, one update per second of bag, `update_range` 5 m.
   - **Demo**: all key frames integrated, surface RMSE <= 5 cm, ESDF RMSE to the exact transform of its own occupied voxels <= 5 cm.
3. Build. OpenVDB 10.0.1 asked for Boost 1.73 (focal has 1.71; lowering the minimum was enough). gcc 11 from the toolchain PPA, as in
   the README. No upstream source file was changed.
4. Data. The last 3.3 GB of `data.bag` were added to the 1.5 GB downloaded earlier. Its start and end times equal the
   `bag_start_time` and `bag_end_time` of `CowAndLady.yaml`. Every third cloud was kept (`kf_interval: 3`), from 4.4 s on (README): 910 clouds.
5. The first Cow and Lady run, at the README's 0.5x, was stopped without being scored: on 2 CPUs the node fell behind the bag, and its ESDF thread
   competed with its own TSDF threads (27 s per update). **Protocol change** (criteria unchanged): all methods now
   run in lock-step, one ESDF update after every 10 integrated clouds. MaiCity (no ESDF) was played at 0.2x.
6. Baselines from `VIS4ROB-lab/voxfield` 78ee640. Its `save_map` writes only the ESDF for two methods; the TSDF was added for the
   evaluation. Range set to VDBblox's (8 m; 70 m on MaiCity), and free-space carving off on MaiCity as in `MaiCity.yaml`.
7. `NaN` voxels appeared in the first MaiCity map, which led to the defects below. The equal-coverage comparison was added after the
   first Cow and Lady results; it does not replace C1.

### Defects found in the released code

| Where | What happens | Evidence |
|---|---|---|
| `src/tools/MarchingCubes.cpp:75-88` | All eight cube corners read the value of the first one, so no cube ever contains a surface | 0 vertices in every released run |
| `src/core/TSDFMap.cpp:859` | The map offset (`offset_x/y/z`) is added to the points (line 390) but not removed before they go back to the sensor frame, so the distance and the viewing angle in the weight are wrong | MaiCity: median weight 5e-5, 1.6e-2 when fixed |
| `src/core/TSDFMap.cpp:970-971` | A weight of 0 on a new voxel gives 0/0; the NaN then stays for good, and such a voxel never becomes an obstacle in the ESDF | 31.0 % (Cow and Lady) and 35.4 % (MaiCity) of the voxels; 10 and 0 voxels when fixed |

`docker/patches/fixes.patch` corrects the three. The comparisons below use them together. They were then tested one by one on MaiCity
(one run each, global map; RMSE in cm at equal coverage as in the second table below; mesh = vertices written by the node with `min_weight` lowered to 1e-4):

| Fixes | NaN voxels | Median weight | Mesh vertices (finite) | Largest coverage | RMSE at 15 % | 50 % | 80 % |
|---|---|---|---|---|---|---|---|
| none | 35.3 % | 6.4e-5 | 0 | 53.7 % | 1.60 | 4.09 | not reached |
| corners | not scored; the TSDF code is the released one | | 213,719 (128,460) | | | | |
| corners + offset | 34.7 % | 0.017 | 1,165,388 (547,356) | 58.2 % | 3.65 | 6.47 | not reached |
| corners + zero weight | 0 | 5e-5 | 193,132 (all) | 87.8 % | 1.51 | 2.27 | 3.25 |
| all three | 0 | 0.016 | 989,899 (all) | 88.3 % | 1.35 | 1.59 | 1.99 |
| offset + zero weight, released corners | not scored | | 0 | | | | |

So the corners give the mesh, the zero-weight check removes the NaN voxels and gives the coverage, and the offset improves the accuracy, but only
together with the zero-weight check. The mesh with all three has an RMSE of 2.01 cm at 72.7 % coverage. The largest weight is 3.3, so the shipped `min_weight: 10` gives no mesh on MaiCity.
`min_weight: 10` in the yaml files equals the largest weight that a voxel can have (`max_weight`, `TSDFMap.h:90`), so only voxels at the cap enter the mesh.

## Result

**Verdicts: C1 FAIL, C2 FAIL, demo FAIL.** Times come from 2 CPU cores of a shared machine (load 4-12), runs one after the other.

### Surface against the ground truth (C1)

RMSE in cm of the zero crossings (marching-cubes vertices) within 0.5 m of the ground truth; "cover" is the share of ground-truth
points with a crossing within 5 cm.

| | Cow and Lady, default weight | Cow and Lady, weight 1e-4 | MaiCity, default weight | MaiCity, weight 1e-4 |
|---|---|---|---|---|
| VDBblox, released | no surface | 24.34 (cover 25.4 %) | no surface | 1.65 (cover 15.9 %) |
| VDBblox, fixed | 4.90 (cover 10.6 %) | 25.75 (39.0 %) | no surface | 2.63 (86.5 %) |
| voxblox | 24.82 (48.6 %) | same | 3.43 (88.9 %) | same |
| Voxfield | 23.79 (47.2 %) | same | 2.45 (86.9 %) | same |

The large values on Cow and Lady are shared by all methods; they come from low-weight voxels, probably Kinect
returns at long range. A fairer view adds voxels from the highest weight down until the same coverage is reached (added afterwards):

| RMSE (cm) at coverage | Cow 10 % | Cow 20 % | Cow 30 % | MaiCity 15 % | MaiCity 50 % | MaiCity 80 % |
|---|---|---|---|---|---|---|
| VDBblox, released | 19.17 | 24.52 | not reached | 1.60 | 4.10 | not reached |
| VDBblox, fixed | 4.90 | 7.42 | 14.65 | 1.35 | 1.59 | 1.99 |
| voxblox | **3.24** | **4.30** | **5.56** | 2.32 | 2.45 | 2.45 |
| Voxfield | 3.93 | 5.03 | 6.39 | **1.22** | **1.26** | **1.56** |

VDBblox caps its weight at 10, so its best voxels are tied, which makes this ranking coarser for it.

### ESDF on Cow and Lady (C2)

| | Mean per update (ms) | Voxels with a distance | RMSE to its own exact transform (cm) | Peak memory (GB) |
|---|---|---|---|---|
| VDBblox, 5 m range | 819 | 6.9 M | 5.47 | 1.16 |
| VDBblox, shipped (0.5 m) | 25 | 0.6 M | 12.25 | 0.40 |
| voxblox | 387 | 2.5 M | 6.69 | 0.94 |
| FIESTA | 348 | 2.5 M | 2.43 | 2.26 |
| VDB-EDT | 395 | 2.5 M | 3.28 | 2.25 |
| Voxfield | **287** | 2.5 M | 4.52 | 2.14 |

VDBblox: sum of its Integrate, Insert, Delete and Update timers, 91 updates; its free-space step (126 ms per cloud at 5 m, 1.5 ms shipped)
is not included. Baselines: their own ESDF timer, 85 updates (881 of the 910 clouds had a pose when they arrived; VDBblox used 909).
VDBblox also fills unobserved space inside its box, hence more voxels: per voxel in the final map its time is about the same as
Voxfield's. With the shipped range, distances outside the box are not refreshed and become stale, which explains at least part of the 12 cm.

TSDF time per cloud on Cow and Lady (global map): about 450 ms, half of it normal estimation (226 ms); voxblox 34 ms with preprocessing, Voxfield 30 ms (integration only).

### Demo

First run:

```
[shipped] tsdf voxels=145702 not_a_number=3142 (2.16%), dropped below
[shipped] tsdf (w>=0.0001) n=9405 rmse_cm=11.64 mae_cm=8.48 median_cm=5.97 far=8.06%
[shipped] surface (w>=0.0001) n=165 rmse_cm=12.60 mae_cm=8.26 median_cm=4.56 far=4.62% gt_within_voxel=0.25%
[shipped] esdf voxels=246843 occupied=179343 free(0,2m)=67500
[shipped] esdf_gt n=67500 rmse_cm=21.45 mae_cm=13.18 median_cm=7.23
[shipped] esdf_edt n=67500 rmse_cm=14.61 mae_cm=6.31 median_cm=0.00
[global] tsdf voxels=739952 not_a_number=262527 (35.48%), dropped below
[fixed] tsdf voxels=673762 not_a_number=2 (0.00%), dropped below
[fixed] tsdf (w>=10) n=26339 rmse_cm=3.52 mae_cm=2.61 median_cm=2.03 far=0.00%
[fixed] surface (w>=10) n=1133 rmse_cm=2.21 mae_cm=1.87 median_cm=1.58 far=0.00% gt_within_voxel=2.65%
[demo] clouds (received, queued, integrated): shipped (268, 268, 268), global (268, 268, 268)
[demo] with fixes.patch: surface RMSE 2.21 cm (not part of the criterion)
[demo] as released: surface RMSE to the ground truth nan cm (<= 5; nan = no surface); ESDF RMSE to its exact distance transform 14.61 cm (<= 5)
[demo] RESULT: FAIL
```

Second run, last lines:

```
[demo] clouds (received, queued, integrated): shipped (268, 268, 268), global (268, 268, 268)
[demo] with fixes.patch: surface RMSE 2.20 cm (not part of the criterion)
[demo] as released: surface RMSE to the ground truth nan cm (<= 5; nan = no surface); ESDF RMSE to its exact distance transform 14.48 cm (<= 5)
[demo] RESULT: FAIL
```

"Integrated" counts clouds taken from the queue. The first one arrives before any pose and is dropped by the node, so 267 of 268 were mapped
(909 of 910 on the whole sequence).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/yinloonga__vdbblox.git
cd yinloonga__vdbblox
docker build --progress=plain -t osrr/yinloonga__vdbblox:demo .
# <data>: put cow_and_lady_gt.ply there (voxblox_cow_extras.zip, https://doi.org/10.3929/ethz-b-000721636);
# the first 1.5 GB of data.bag are downloaded into it. <data> and <out> must be writable by uid 1000.
docker run --rm -v <data>:/data -v <out>:/out osrr/yinloonga__vdbblox:demo

# Whole sequence, 5 m ESDF range (put data.bag in <data> first)
docker run --rm -v <data>:/data osrr/yinloonga__vdbblox:demo python3 /catkin_ws/docker/filter_bag.py /data/data.bag /data/cow.bag \
  /camera/depth_registered/points 3 4.4 /kinect/vrpn_client/estimated_transform
docker run --rm -e LOCKSTEP=10 -v <data>:/data -v <out>:/out osrr/yinloonga__vdbblox:demo \
  /catkin_ws/docker/run_map.sh wide /data/cow.bag CowAndLady.yaml kf_interval=1.0 update_range=5.0      # add -e FIXED=1 for the fixes

# Baselines (voxblox | fiesta | voxedt | voxfield)
docker build --progress=plain -t osrr/yinloonga__vdbblox:baselines -f docker/baselines/Dockerfile.voxfield docker
docker run --rm -v <data>:/data -v <out>:/out osrr/yinloonga__vdbblox:baselines /ws/docker/baselines/run_baseline.sh \
  voxfield voxfield /data/cow.bag cow update_esdf_every_n_sec=-10.0 max_ray_length_m=8.0 update_mesh_every_n_sec=0.0 publish_map_every_n_sec=0.0
```

## Limitations / notes

- No number of the paper was compared; its settings, metrics and baselines' parameters are unknown. The metrics here are my own.
- Newer College, KITTI and MARSIM were not run, nor the quadrotor experiments. MaiCity: TSDF only, sequence 01 (the paper's is unknown).
- Each full-sequence run was done once; the demo (first 41 s) twice, and the released MaiCity map twice, with nearly the same numbers.
- VDBblox sets its number of threads to the host's cores minus its load average, so its speed depends on what else runs.
- The ESDF is only propagated with `update_local: true` (`ESDFMap::isInRange` returns false otherwise), and that mode deletes the TSDF of all but
  the last few key frames. One run cannot give both a global mesh and an ESDF.
- `OMP_WAIT_POLICY=passive` was set for VDBblox so that idle OpenMP threads do not use up the CPU quota.
- The ESDF was not rerun with the fixes, so their effect on its time and error is unknown.
- Builds used 2 jobs and runs 2 CPUs.

## Reviewer note (2026-12-23)

- Result `partial` confirmed: the code builds (with a CMakeLists.txt written by us) and maps both datasets, but the paper is not public, no number of it was compared, and the two claims of the abstract did not hold in our own tests.
- The defects were confirmed in the source. In `ExtractTriangleMesh` the neighbour index `idx` is computed and never used, so all corners have the same sign and no triangle can appear. The offset is added to `points_G` and `origin` (lines 390 and 400) but not removed before `T_C_G` is applied (line 859). The division at line 971 has no check for a zero sum of weights.
- The MaiCity surface errors at weight 1e-4 were recomputed from the saved maps with a separate script: 1.65 cm (coverage 15.8 %), 2.63 cm (86.5 %), 3.43 cm (88.9 %) and 2.45 cm (86.9 %) for the released code, the fixed code, voxblox and Voxfield, and 35.4 % of NaN voxels in the released map. They agree with the table.
- The mean ESDF update of 819 ms is the sum of the four timers in the log; its spread is large (standard deviation of the main one 618 ms), and all times come from 2 CPUs of a shared machine. The authors' own hardware and range may give another picture.
- The criteria were written at 00:24, before the first run of a mapper; the change to lock-step runs is noted there and left them unchanged.

## Changes for the pull request (2026-12-23)

- `docker/vdbblox_ros.cmake`: the evaluation node and the patched library are now optional, so that the file also works alone as
  `vdbblox_ros/CMakeLists.txt`. Tested in a fresh workspace in the demo image: the package builds, `vdbblox.launch` runs with `MaiCity.yaml`,
  and `/save_vdb_volume` writes a mesh file with 0 vertices (released code, shipped configuration).
- `docker/unindex_bag.py`: explicit error messages instead of `assert`. Comments and image names in the Dockerfiles.
- The image was rebuilt inside a container from the files of this branch (package and patched copy only), and the demo was run from a data folder that held
  only `cow_and_lady_gt.ply`. `BAG_URL` pointed to a local copy of `data.bag`, so the download from the dataset server was not tested again. Same outcome:
  all 268 clouds taken, no surface as released, ESDF 14.44 cm, 2.20 cm with the fixes, `RESULT: FAIL`. Preparing the bag took about 16 minutes on 2 cores, the maps about 6.
