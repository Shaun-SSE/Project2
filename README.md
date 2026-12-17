# Towards GNSS-Independent Localization of Agricultural Field Robots: An Experimental Comparison of EKF-Based Sensor Fusion and LiDAR-Inertial Odometry in a Solar Park

## Overview

This repository contains the research code, experimental results and supporting materials associated with the paper *Towards GNSS-Independent Localization of Agricultural Field Robots: An Experimental Comparison of EKF-Based Sensor Fusion and LiDAR-Inertial Odometry in a Solar Park*, conducted within the NAVION project at Hanze University of Applied Sciences, the Netherlands.

The research investigates localisation approaches for autonomous agricultural and land maintenance robots operating in environments where Global Navigation Satellite System (GNSS) positioning is intermittent or degraded, such as solar parks and greenhouses.

The approaches were evaluated using a real-world dataset recorded by an autonomous mower operating in a solar park in Emmen, the Netherlands.

## Research Objectives

The project investigates three complementary approaches to improving localisation accuracy and robustness in GNSS-degraded environments:

- Extended Kalman Filter (EKF) based sensor fusion.
- LiDAR-inertial simultaneous localisation and mapping (SLAM).
- Comparative evaluation of LiDAR-based and LiDAR-inertial odometry algorithms.

## Repository Structure

The repository is organised into separate folders corresponding to the three lines of investigation.

| Folder | Description |
|---|---|
| [ekf](https://github.com/felipenmartins/NAVION_Project/tree/main/ekf) | Extended Kalman Filter based localisation and sensor fusion. |
| [lio_sam](https://github.com/felipenmartins/NAVION_Project/tree/main/lio_sam) | LIO-SAM implementation, adaptation and evaluation. |
| [lidar_comparison](https://github.com/felipenmartins/NAVION_Project/tree/main/lidar_comparison) | Comparative evaluation of FAST-LIO2, KISS-ICP and LIO-SAM, including reference uncertainty analysis. |

### Extended Kalman Filter

Investigation of an Extended Kalman Filter fusing inertial measurements with wheel odometry or RTK-GNSS position updates. The implementation evaluates localisation performance under different sensor fusion configurations, including simulated GNSS outages.

### LiDAR-Inertial SLAM

Investigation of the LIO-SAM framework, including loop closure, scan deskewing and localisation performance during a simulated LiDAR outage.

### Comparative Odometry Evaluation

Comparison of FAST-LIO2, KISS-ICP and LIO-SAM without GNSS input against a commercial GNSS/INS reference system. The investigation also considers the uncertainty of the reference system and the impact of solar panel coverage on localisation accuracy.

## Key Findings

- The EKF tracked the reference trajectory when absolute position updates were available but exhibited rapid drift in their absence.
- FAST-LIO2 achieved the lowest overall horizontal Absolute Pose Error (APE) RMSE of 0.183 m without GNSS input.
- FAST-LIO2 demonstrated the smallest degradation in localisation performance under solar panels.
- KISS-ICP achieved the highest accuracy in open sections, with a horizontal APE RMSE of 0.127 m.

The results demonstrate the potential of LiDAR-inertial odometry for GNSS-independent localisation in solar parks and highlight the importance of assessing reference system uncertainty when independent ground truth is unavailable.

## Software and Dependencies

The implementations and evaluation tools make use of several external software frameworks and libraries, including:

- ROS 2 Jazzy
- Gazebo
- LIO-SAM
- fast_lio2
- FAST_LIO_ROS2
- kiss-icp
- GTSAM
- Livox-SDK2
- livox_ros_driver2
- Point Cloud Library (PCL)
- fixposition_driver
- NumPy
- Pandas
- Matplotlib

Software requirements and dependencies vary between the individual folders.

Third-party software remains subject to its respective licensing terms.

## Data Availability

Experimental results, analysis scripts and supporting materials are available within the respective folders.

A versioned archive of the research materials will be made available through Zenodo to support long-term accessibility and academic citation.

## Authors

Code and data analysis made by the master students Shaun Hogan, Cédric Busman, and Miraç Ince when working on the NAVION project at Hanze University of Applied Sciences.

## Licensing

The original source code developed by the project contributors is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.

Original research data and experimental results for which the project contributors hold licensing rights are licensed under the Creative Commons Attribution 4.0 International (CC BY 4.0) licence. See the [LICENSE-DATA](LICENSE-DATA) file for details.

Third-party software, source code, robot models and other externally supplied materials remain subject to their respective licensing terms and permissions. The licences applied to this repository do not supersede existing third-party licences or copyright notices.

## Citation

If you use the software, research data or results from this repository in academic work, please cite the associated research publication and repository.

Citation metadata is provided in the `CITATION.cff` file.

## Acknowledgements

This research was conducted within the Navion project.

The authors gratefully acknowledge [Vector Machines](https://vectormachines.nl/) and the project partners for their support and provision of experimental resources.
