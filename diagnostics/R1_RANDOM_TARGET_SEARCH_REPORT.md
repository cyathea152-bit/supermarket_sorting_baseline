# R1 — Random Target Search + 3D Lock

## Git baseline

```text
BASE_COMMIT = b3555f928f03f36bfff0d7150ff67fa85179e387
branch = V3
start status = CLEAN
start log = b3555f9 txt
```

The current branch had retained the trained dataset/model but not the already
verified nine-class task-filter/RGB-D/FK source. Those source files and their
tests were recovered from the repository's read-only
`backup/v3-before-yolo-rollback-20260814` history, then R1 was implemented on
top without switching branches or rewriting history.

Changed files for this stage are the nine-class perception/FK helpers,
`perception/random_target_lock.py`, `random_target_search.py`, the R1-safe
launcher, their tests, FK provenance, and this diagnostics evidence.

## Pre-change code audit

1. Task subscription/parsing: restored in `perception/kele_detect.py::task_cb`
   and independently consumed in `random_target_search.py::task_cb`; public
   JSON parsing is in `perception/target_selector.py::current_task_target`.
2. `targets[0].kind`: stored as `KeleDetectNode.current_task.kind` and
   `MultiFrameTargetLock.target_kind`.
3. YOLO entry: `KeleDetectNode.rgb_cb -> YoloBackend.detect`.
4. Exact-kind filtering: `rgbd_localization.localize_task_candidates`; no
   fallback path exists.
5. RGB callback: `KeleDetectNode.rgb_cb`.
6. Aligned depth callback: `KeleDetectNode.depth_cb`.
7. CameraInfo callback: `KeleDetectNode.camera_info_cb`.
8. `T_base_camera`: `camera_transform_provider.compute_from_joint_positions`,
   using only public `/joint_states` and the audited public MMK2 chain.
9. Base route/control: legacy `client_task_1.py::follow_route`; R1 reuses the
   same `/cmd_vel` interface, acceleration limits, and two exercised route
   points in `random_target_search.py`.
10. Prior code had only a single-class world-frame detection median followed
    immediately by grasp phases. R1 adds explicit search, candidate,
    synchronized 3D validation, and multi-frame locking, and launches no grasp
    controller.

## Implementation

```text
WAIT_TASK
  -> SEARCH_TARGET
  -> TARGET_CANDIDATE
  -> TARGET_3D_VALIDATE
  -> TARGET_LOCKED
```

The first observation point is the robot pose read from public `/odom` when the
task arrives. It is not a product coordinate and preserves the trained full
shelf overview. If no valid task-class frame is seen, search advances to the
two existing public route points `[1.92, 2.475]` and `[0.852, 2.475]`.
Timeout starts only after perception publishes its first diagnostics frame, so
model startup time cannot cause a false search miss.

Each accepted sample records kind, confidence, bbox, RGB/Depth/Joint stamps,
robust central-ROI depth ratio, `P_camera`, and `P_base`. Invalid/zero depth,
low valid ratio, invalid CameraInfo, RGB–Depth mismatch, invalid FK/joint skew,
and invalid 3D points are explicitly rejected. Five unique synchronized RGB
frames are required. A 0.15 m outlier gate, per-axis standard-deviation gate,
median coordinates, and max consecutive jump are used for the lock.

The R1 node has publishers only for `/cmd_vel`, head commands, state, and lock
diagnostics. It has no arm, gripper, spine, delivery, or grasp publisher. On
lock it publishes a hard zero Twist every tick and cannot transition beyond
`TARGET_LOCKED`.

## Static verification

Official Client image, with bytecode redirected to `/tmp` because the baseline
mount is intentionally read-only:

```text
python3 -m compileall ... = PASS
python3 -m unittest discover -s tests -v = PASS (47/47)
```

Coverage includes exact task filtering, non-target no-fallback, invalid depth,
camera projection, homogeneous base transform, public-model FK equivalence,
multi-frame lock, duplicate-frame rejection, jump rejection, and no-target
observation timeout/continuation.

## GUI ROS runtime

Official Server/Client images ran on isolated `ROS_DOMAIN_ID=101` with:

```text
SUPERMARKET_RANDOMIZE=1
SUPERMARKET_RANDOMIZE_OBSTACLES=0
SUPERMARKET_HEADLESS=0
MUJOCO_GL=glfw
```

The first GUI start exposed an X11 authorization failure
(`GLFW Failed to open display :1`); minimal `xhost +si:localuser:root`
authorization fixed it. Later MESA `iris` probe warnings were non-fatal: the
Server remained live and published odom/RGB at about 24/23 Hz. With GUI Server
VRAM pressure, YOLO safely fell back to CPU and still locked in seconds.

| seed | kind | views | confidence | P_camera m | P_base m | samples | std m | max jump m | depth ratio |
|---:|---|---:|---:|---|---|---:|---|---:|---:|
| 31 | sanmingzhi | 1 | 0.916684 | `[-0.959290,-1.012289,6.098]` | `[6.382171,0.994801,0.569337]` | 5 | `[0,1.11e-16,6.66e-15]` | 0 | 1.00 |
| 32 | sanmingzhi | 1 | 0.891668 | `[-0.740641,-1.665165,5.877]` | `[6.382824,0.776152,1.258602]` | 5 | `[0,1.11e-16,0]` | 3.33e-16 | 0.65 |

The large seed-to-seed change, especially base Z `0.569 -> 1.259 m`, proves
the second run did not reuse a prior coordinate. In the non-task/empty close
views collected during search debugging, no lock occurred and the controller
advanced observation points without fallback. A late subscription to the
transient-local result topic returned the seed32 lock payload, and `/cmd_vel`
was `[linear.x=0, angular.z=0]` after lock.

## Known limitations

- R1 stops at a base-relative 3D lock. It intentionally does not calculate or
  execute any grasp pose.
- The final nine-class model is trained primarily on the full-shelf overview;
  extremely close, cropped product views can yield no detections. The dynamic
  task-start overview is therefore the primary search view, with the existing
  near points retained only as safe follow-up observations.
- Random obstacles were deliberately disabled. Navigation with randomized
  obstacles belongs to a later stage.

## Gate

```text
R1_RANDOM_TARGET_SEARCH = PASS
R1_TARGET_3D_LOCK = PASS
R1_GRASP_ALLOWED = false
R1_RANDOM_OBSTACLES_ALLOWED = false
R1_NEXT_STAGE = R2_RANDOM_TARGET_PICK
```

Structured runtime evidence is in `r1_random_target_search_runtime.json`.
