# LIO-SAM: Detailed Investigation

**Mirac Ince** — Smart Systems Engineering Masters, Hanze University of Applied Sciences, Groningen

---

## II. Methods

### A. LIO-SAM Algorithm Overview

LIO-SAM is a tightly-coupled LiDAR-IMU SLAM framework that estimates the robot trajectory by jointly optimising LiDAR scan matching and IMU preintegration within a factor graph [5]. A factor graph represents the robot trajectory as a set of nodes — each node is a pose estimate — connected by edges that represent sensor-derived constraints. This structure allows the system to correct past estimates when new information, such as a loop closure, becomes available.

The system consists of four modules. The IMU preintegration module integrates raw accelerometer and gyroscope measurements between LiDAR frames to produce a high-frequency motion prior, which initialises the scan matching step and constrains the graph when LiDAR data is unavailable. The image projection module converts the raw Livox point cloud into a range image and applies deskewing to correct motion distortion within each scan. The feature extraction module identifies edge and surface features that are stable and repeatable across consecutive frames. The map optimisation module performs scan-to-map matching against a local keyframe window, adds the result as a factor, and calls GTSAM to solve the optimisation.

Loop closure is handled by searching for previously visited keyframes within a configurable spatial and temporal radius. When a candidate is found, ICP computes a relative transformation between the current scan and a stored submap. If the ICP fitness score falls below a threshold, the match is accepted as a loop constraint, reducing long-term drift.

Deskewing corrects for motion distortion that occurs because the Livox MID360 takes 100 ms to complete one scan. During this interval the robot is moving, so points at the beginning and end of the same frame correspond to different physical positions. LIO-SAM uses IMU data to estimate the robot motion throughout the scan window and transforms each point back to a common reference time, producing a geometrically consistent point cloud.

### B. System Configuration

The dataset was recorded using a Livox MID360 LiDAR and an integrated IMU on a Vector Machines autonomous mower at the Emmen solar park. The sensor package was provided as a ROS2 bag file containing LiDAR, IMU, and RTK-GPS topics. LIO-SAM was configured to match the dataset by modifying the following parameters from their defaults.

**Table I. LIO-SAM Parameters Modified for the Emmen Dataset**

| Parameter | Value used | Default | Reason |
|---|---|---|---|
| `sensor` | livox | velodyne | Livox MID360 sensor type |
| `N_SCAN` | 64 | 16 | 64 virtual scan lines covering -7 to +52 deg vertical FOV |
| `Horizon_SCAN` | 4000 | 1800 | MID360 horizontal resolution |
| `pointCloudTopic` | /livox/lidar | /points_raw | Dataset topic name |
| `imuTopic` | /livox/imu | /imu_raw | Dataset topic name |
| `extrinsicTrans` | [0.011, 0.023, -0.044] m | [0, 0, 0] | IMU-to-LiDAR offset from robot URDF |
| `loopClosureEnableFlag` | false / true | false | Both configurations tested separately |
| `historyKeyframeFitnessScore` | 0.4 | 0.3 | Default too strict; loop closure never triggered |
| `useImuHeadingInitialization` | false | true | No GPS input during operation |

IMU noise parameters were taken from the Livox MID360 datasheet and are sensor-specific constants that do not change between datasets.

### C. Source-Level Fixes Required to Enable Deskewing

During initial testing, LIO-SAM printed a warning on every scan frame and silently disabled deskewing. Four separate bugs in the `imageProjection.cpp` source file were identified and corrected.

**Fix 1 - Field name mismatch.** LIO-SAM expected the per-point timestamp field to be named `time`, but the Livox ROS2 driver publishes it as `timestamp`. The field name was corrected in the point cloud struct definition.

**Fix 2 - Read-after-move on point cloud buffer.** LIO-SAM called PCL's `fromROSMsg` to convert the incoming point cloud message, then read per-point timestamps from the original message afterward. The `fromROSMsg` function internally uses `std::swap` to move the raw data buffer out of the source message, leaving it empty. Timestamps were moved to be read before the conversion call.

**Fix 3 - Type mismatch on timestamp values.** The per-point timestamp was assumed to be an integer in nanoseconds. The Livox driver encodes it as a float in seconds, ranging from 0.0 to 0.1 within each frame. Reading the wrong type produced garbage values that caused the IMU buffer check to fail. The field was recast to the correct floating-point type.

**Fix 4 - IMU buffer requirement incompatible with offline playback.** LIO-SAM requires IMU data covering the full 100 ms scan window before deskewing can proceed. During offline bag replay, LIO-SAM processes each scan immediately as it arrives, so future IMU messages for the same window have not yet been published. The buffer check was relaxed to allow partial deskewing during replay, which is the correct behaviour for offline scenarios.

After these four fixes, the deskewing warning no longer appeared and per-point timestamps were correctly consumed by the IMU integration step.

### D. Evaluation Methodology

Trajectories were evaluated using the `evo_ape` tool with SE(3) Umeyama alignment. This alignment finds the best rotation and translation that maps the estimated trajectory onto the reference before computing error. It is the standard method for evaluating SLAM systems that do not use GPS as input, because the estimated trajectory and the GPS reference begin in completely different coordinate frames.

LIO-SAM initialises at position (0, 0, 0) in its own local map. The RTK-GPS reference operates in an ENU coordinate frame where the robot starting position is approximately (-135 m, -215 m). Comparing the two without alignment produces an apparent error of around 250 m, which is simply the distance between coordinate origins and carries no information about trajectory quality. SE(3) alignment removes this offset, and the remaining residual represents actual drift accumulated over the run.

The estimated trajectory was recorded from the `/lio_sam/mapping/odometry` topic and the reference from `/fixposition/odometry_enu`. Both were saved as TUM-format files and evaluated with `evo_ape` using translational error only. The reported metric is APE RMSE (Absolute Pose Error, Root Mean Square Error). Three configurations were evaluated by replaying the same bag file with a clean container state for each run, changing only the variable under test.

---

## III. Results

### A. GPS Reference Quality

The RTK-GPS reference trajectory was analysed separately before interpreting RMSE values. For the first 231 seconds, GPS covariance is near zero, indicating a clean RTK fix in open sky. After t = 231 s the robot moves under the solar panel array and covariance rises sharply, indicating degraded signal quality. Elevated RMSE values in the under-panel section therefore partly reflect reduced reference accuracy rather than only SLAM error.

### B. Configuration Comparison

Three configurations were tested progressively, each enabling one additional feature over the previous baseline. Enabling loop closure reduced RMSE by 10.6% relative to the baseline. Enabling deskewing on top produced a further small improvement, giving a total reduction of 11.5%.

**Table II. LIO-SAM APE RMSE Across Tested Configurations**

| Configuration | APE RMSE | Change vs baseline |
|---|---|---|
| Loop closure OFF, deskewing OFF | 0.322 m | — |
| Loop closure ON, deskewing OFF | 0.288 m | -10.6% |
| **Loop closure ON, deskewing ON** | **0.285 m** | **-11.5%** |

### C. Error Over Time

APE is low and stable for the first 200 seconds while the robot travels in open areas. It rises after t = 231 s as the robot enters the panel area, coinciding with both the GNSS degradation identified in Section III-A and the most geometrically challenging part of the route, where repetitive panel structure reduces the distinctiveness of available scan features.

### D. Segment Analysis

The route was split into four segments to understand where each feature contributes. Table III reports per-segment RMSE for the loop-ON configuration with and without deskewing. Deskewing improved three of the four segments. The largest gain was in the open area (0.064 m), where robot speed is highest and scan distortion is most significant. Under the panels, deskewing made no measurable improvement because the robot moves slowly there, producing negligible scan distortion. The dominant error source in that section is localisation drift, not motion distortion.

**Table III. Per-Segment APE RMSE**

| Segment | Loop closure only (m) | + Deskewing (m) |
|---|---|---|
| Open area (before panels) | 0.157 | 0.093 |
| GPS degradation entry zone | 0.344 | 0.330 |
| Under panels (deepest section) | 0.501 | 0.510 |
| Recovery (exiting panels) | 0.311 | 0.288 |

### E. Failure Mode: LiDAR Outage Simulation

To test system robustness, LiDAR data was removed from the bag for a 50-second window to simulate a sensor outage. During the blackout the system continued using IMU preintegration alone. The system drifted at approximately 12 mm/s, reaching a peak error of nearly 0.8 m. When LiDAR data returned, recovery took a further 80 seconds because LIO-SAM has no re-localisation mechanism: once tracking is lost, it cannot match the current scan against the existing map to recover its position.

---

## IV. Discussion

### A. Overall Accuracy

LIO-SAM achieved an APE RMSE of 0.285 m on the Emmen dataset in the best configuration, using no GPS input during operation. This compares favourably to the fast_limo baseline of 1.098 m reported in the Vector Machines benchmark document. A direct numerical comparison is not straightforward: fast_limo operates in the GPS coordinate frame and uses GPS as part of its input, making a direct comparison against the GPS reference valid. LIO-SAM requires SE(3) alignment before the error can be meaningfully interpreted, so the 0.285 m figure reflects aligned residual drift rather than absolute global positioning error.

### B. Effect of Loop Closure

Loop closure reduced RMSE from 0.322 m to 0.288 m. The improvement was modest relative to what loop closure can achieve in other environments. The robot followed a single elongated loop with limited spatial overlap between outgoing and return paths, which reduces loop closure opportunities. The repetitive solar panel structure also reduces ICP match quality during candidate matching. The fitness score threshold was relaxed from 0.3 to 0.4 to allow any loop closures to register; the stricter default rejected all candidates on this dataset.

### C. Effect of Deskewing

Deskewing produced consistent improvement in segments where the robot moved at normal speed, with the largest gain in the open area (0.064 m). Under the panels, where robot speed is low, deskewing had no measurable effect. This confirms that deskewing is primarily beneficial in faster-moving scenarios and its value depends on the operating speed profile of the robot.

### D. Failure Mode and Re-localisation Limitation

The failure mode test revealed a fundamental limitation for practical agricultural deployment. A 50-second sensor outage caused 0.8 m of drift and an 80-second recovery delay. LIO-SAM has no mechanism to match the current scan against the existing map after tracking is lost, which is a critical gap for environments where sensors can be temporarily occluded by animals, equipment, or structural elements. The most practical mitigation is global scan-to-map matching: when IMU-only drift exceeds a threshold, compare the current LiDAR scan against the existing map using a global ICP method to re-establish the pose estimate without requiring a complete restart.

### E. Limitations

The evaluation is based on a single dataset from one project partner and may not generalise to other environments. The RTK-GPS reference reliability degrades in the under-panel section, so RMSE values there should be interpreted with reference quality in mind. The GPS antenna lever arm correction was not applied to the ground truth trajectory; this introduces a small uncompensated error during the U-turn that affects all configurations equally and does not affect relative comparisons between runs.

---

[5] T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, D. Rus. *LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping.* IEEE/RSJ IROS, 2020.
