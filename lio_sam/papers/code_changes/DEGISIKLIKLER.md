# Code Changes — Annotated Summary

This folder contains modified source files for adapting LIO-SAM to the Livox MID360 sensor.

---

## Upstream Software and Licensing

The modified source files and configuration in this
directory are derived from LIO-SAM (Tightly-coupled
Lidar Inertial Odometry via Smoothing and Mapping).

Original project:
https://github.com/TixiaoShan/LIO-SAM

Copyright (c) 2020, Tixiao Shan.

The original LIO-SAM software is licensed under the
BSD 3-Clause License. See LICENSE-LIO-SAM for the
full licence text.

Modifications were made as part of the Navion project
to adapt LIO-SAM for use with the Livox MID360 sensor.

The implementation is based on a ROS 2 version of
LIO-SAM. The exact upstream fork and commit used
during the research are no longer available.

The original LIO-SAM licensing conditions remain
applicable to the derived source code.

---

## 1. imageProjection.cpp

This file organizes raw LiDAR points into a structured range image for downstream feature extraction. Three critical changes were made for Livox compatibility.

---

### Change 1 — Dense Flag Fix (line ~271)

**What changed:**
```cpp
pcl::removeNaNFromPointCloud(*laserCloudIn, *laserCloudIn, indices);
laserCloudIn->is_dense = true;  // ADDED
```

**Why:** Livox point clouds occasionally return `is_dense = false`. The downstream code crashes when it encounters this. After manually removing NaN points, the cloud is guaranteed clean — forcing `is_dense = true` lets the system continue safely.

---

### Change 2 — Ring Channel Bypass (line ~295)

**What changed:**
```cpp
// BEFORE (only Velodyne bypass existed):
if (sensor == SensorType::VELODYNE) {
    ringFlag = 2;
} else {
    RCLCPP_ERROR(..., "Point cloud ring channel not available");
    rclcpp::shutdown();  // crash
}

// AFTER (Livox added):
if (sensor == SensorType::VELODYNE || sensor == SensorType::LIVOX) {
    ringFlag = 2;
}
```

**Why:** Velodyne provides a `ring` field per point indicating which horizontal scan ring it belongs to. Livox does not have this field. The original code crashed on the first Livox message. By adding Livox to the bypass group, the crash is prevented — row assignment is handled separately via angle calculation in Change 3.

---

### Change 3 — Angle-Based Column Assignment (line ~600) ⭐ MOST CRITICAL

**What changed:**
```cpp
// BEFORE: sequential assignment (incorrect for Livox)
// 1st point → col 1, 2nd point → col 2, 3rd point → col 3...
// Livox points arrive in arbitrary angular order, making this meaningless

// AFTER: angle-based assignment (correct)
else if (sensor == SensorType::LIVOX)
{
    float horizonAngle = atan2(thisPoint.x, thisPoint.y) * 180 / M_PI;
    static float ang_res_x = 360.0 / float(Horizon_SCAN);
    columnIdn = -round((horizonAngle - 90.0) / ang_res_x) + Horizon_SCAN / 2;
    if (columnIdn >= Horizon_SCAN)
        columnIdn -= Horizon_SCAN;
}
```

**Why this is critical:**
LIO-SAM's feature extraction computes curvature between neighboring columns in the range image. For this to be meaningful, columns must be spatially ordered by horizontal angle.

With sequential assignment, points at arbitrary angles ended up as neighbors — curvature values were nonsensical, feature extraction produced garbage, scan matching failed, and GTSAM IMU preintegration exploded ("Large velocity, reset IMU-preintegration!").

With angle-based assignment, each point is placed in the column corresponding to its horizontal direction — neighbors in the image are genuine spatial neighbors.

---

## 2. mapOptmization.cpp

This file manages the GTSAM factor graph, runs scan matching, and performs loop closure.

---

### Change 1 — Loop Closure Code Activated (line ~947)

**What changed:**
```cpp
// BEFORE: conditional was commented out, extractNearby() always ran
// if (loopClosureEnableFlag == true)
// {
//     extractForLoopClosure();
// } else {
//     extractNearby();
// }
extractNearby();

// AFTER: conditional restored
if (loopClosureEnableFlag == true)
{
    extractForLoopClosure();
} else {
    extractNearby();
}
```

**Why:** `loopClosureEnableFlag: true` was set in params.yaml, but the branch that calls loop closure keyframe extraction was commented out. The system appeared to have loop closure enabled but never executed it. Restoring this conditional dropped RMSE from 0.337 m → 0.303 m.

---

### Change 2 — Cloud Size Threshold Lowered (line ~553)

**What changed:**
```cpp
// BEFORE: thresholds designed for dense Velodyne clouds
if (cureKeyframeCloud->size() < 300 || prevKeyframeCloud->size() < 1000)
    return;

// AFTER: adapted for sparse Livox feature clouds
if (cureKeyframeCloud->size() < 50 || prevKeyframeCloud->size() < 100)
    return;
```

**Why:** Before running ICP for loop closure, the code checks minimum point cloud size. Velodyne's dense point clouds easily exceed 300/1000 points per keyframe. Livox's non-repetitive scan pattern produces sparser feature clouds — the threshold was never reached, so every loop closure candidate was silently rejected before ICP ran. Lowering thresholds dropped RMSE from 0.303 m → 0.288 m.

---

## 3. params.yaml

Configuration file — parameter changes without source code modification.

---

### Change 1 — N_SCAN: 6 → 64

```yaml
# Before
N_SCAN: 6

# After
N_SCAN: 64
```

**Why:** N_SCAN defines the number of rows in the range image. 6 rows is insufficient even for a 16-channel Velodyne. MID360's -7° to +52° vertical FOV (~60°) is represented with 64 virtual scan lines.

---

### Change 2 — Extrinsic Rotation: Identity Matrix

```yaml
# Before: incorrect values
extrinsicRot: [ ... wrong values ... ]
extrinsicRPY: [ ... wrong values ... ]

# After: identity (no rotation between IMU and LiDAR)
extrinsicRot:  [ 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 ]
extrinsicRPY:  [ 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 ]
```

**Why:** IMU and LiDAR share the same physical body with no relative rotation. Identity matrix means no transformation applied.

---

### Change 3 — Loop Closure Parameters

```yaml
# Before
historyKeyframeSearchNum: 25
historyKeyframeFitnessScore: 0.3

# After
historyKeyframeSearchNum: 50      # larger submap for ICP
historyKeyframeFitnessScore: 0.4  # relaxed ICP acceptance threshold
```

**Why:**
- `historyKeyframeSearchNum`: Number of past keyframes forming the submap used for ICP matching. 50 covers a larger spatial area, improving match quality.
- `historyKeyframeFitnessScore`: ICP fitness score threshold (lower = stricter). 0.3 was too strict for Livox's sparse features — valid loop closures were being rejected. Relaxing to 0.4 allowed more constraints into the factor graph.

---

## Summary Table

| File | Line | Change | Effect |
|---|---|---|---|
| imageProjection.cpp | ~271 | `is_dense = true` after NaN removal | Prevents crash |
| imageProjection.cpp | ~295 | LIVOX added to ring bypass | Prevents crash |
| imageProjection.cpp | ~600 | Angle-based column assignment | Fixes feature extraction |
| mapOptmization.cpp | ~947 | Loop closure code uncommented | RMSE 0.337 → 0.303 m |
| mapOptmization.cpp | ~553 | Cloud size threshold 300/1000 → 50/100 | RMSE 0.303 → 0.288 m |
| params.yaml | — | N_SCAN: 6 → 64 | Correct range image size |
| params.yaml | — | extrinsicRot/RPY → identity | Correct IMU-LiDAR alignment |
| params.yaml | — | historyKeyframeSearchNum: 25 → 50 | Better ICP coverage |
| params.yaml | — | historyKeyframeFitnessScore: 0.3 → 0.4 | More loop constraints accepted |
