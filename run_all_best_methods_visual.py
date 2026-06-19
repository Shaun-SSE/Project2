#!/usr/bin/env python3
"""
Visual sequential benchmark runner.

This version is meant to reproduce the manual/best runs more closely:
- Starts ONE rich analysis node.
- Runs all methods sequentially.
- Uses visualization ON where this matched your best manual runs:
  - FAST-LIO2: rviz:=true
  - KISS-ICP: visualize:=true
  - LIO-SAM: ros2 launch lio_sam run.launch.py, no RViz killing
- Uses max_dt=0.02 by default for stricter matching, matching the older analysis style.
- Keeps FAST-LIO1 as bag-only because /fast_limo/odometry is already in the bag.

Run:
  python3 run_all_best_methods_visual.py

Optional:
  python3 run_all_best_methods_visual.py --max-dt 0.05
"""

import argparse
import datetime
import os
import signal
import subprocess
import time


PROJECT_DIR = os.path.expanduser("~/proj2_ws/Project2")


def make_source_cmd(project_dir):
    return (
        f"cd {project_dir} && "
        "source /opt/ros/jazzy/setup.bash && "
        "source install/setup.bash && "
    )


def run_shell(cmd, source_cmd, log_path=None):
    full_cmd = source_cmd + cmd

    if log_path is None:
        stdout = subprocess.DEVNULL
        stderr = subprocess.STDOUT
        file_handle = None
    else:
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        file_handle = open(log_path, "w")
        stdout = file_handle
        stderr = subprocess.STDOUT

    proc = subprocess.Popen(
        full_cmd,
        shell=True,
        executable="/bin/bash",
        stdout=stdout,
        stderr=stderr,
        preexec_fn=os.setsid,
    )
    proc._log_file_handle = file_handle
    return proc


def close_log(proc):
    fh = getattr(proc, "_log_file_handle", None)
    if fh is not None:
        try:
            fh.close()
        except Exception:
            pass


def stop_process(proc, name="process", sig=signal.SIGINT, timeout=10):
    if proc is None:
        return

    if proc.poll() is not None:
        close_log(proc)
        return

    print(f"Stopping {name}...")
    try:
        os.killpg(os.getpgid(proc.pid), sig)
        proc.wait(timeout=timeout)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    finally:
        close_log(proc)


def cleanup_methods_only():
    """
    Important:
    Do NOT kill localization_analysis_all_rich.py here.
    Do NOT use pkill -f python3.
    """
    print("Cleaning method/bag processes only...")
    subprocess.run(
        "pkill -f bag_republisher.py || true; "
        "pkill -f ekf_node || true; "
        "pkill -f fast_lio || true; "
        "pkill -f kiss || true; "
        "pkill -f lio_sam || true; "
        "pkill -f rviz2 || true; "
        "rm -f /dev/shm/fastrtps_* || true",
        shell=True,
        executable="/bin/bash",
    )
    time.sleep(5)


def run_bag(cloud_mode, include_topics, result_dir, source_cmd, log_name):
    include_str = " ".join(include_topics)
    cmd = (
        "python3 bag_republisher.py "
        f"--cloud-mode {cloud_mode} "
        f"--include {include_str}"
    )

    print(f"Running bag with cloud-mode={cloud_mode}")
    proc = run_shell(cmd, source_cmd, os.path.join(result_dir, log_name))
    proc.wait()
    close_log(proc)
    print("Bag run finished.")
    time.sleep(3)


def run_fast_lio1_bag_only(result_dir, source_cmd):
    print("\n==============================")
    print("RUN 1: FAST-LIO1 from bag only")
    print("==============================")

    run_bag(
        cloud_mode="raw",
        include_topics=[
            "/fast_limo/odometry",
            "/fixposition/odometry_enu",
            "/vector_robot_controller/odom",
        ],
        result_dir=result_dir,
        source_cmd=source_cmd,
        log_name="bag_fast_lio1.log",
    )


def run_fast_lio2_visual(result_dir, source_cmd, fastlio_config, startup_wait):
    print("\n==============================")
    print("RUN 2: FAST-LIO2 live with RViz")
    print("==============================")

    method = run_shell(
        "ros2 launch fast_lio mapping.launch.py "
        f"config_file:={fastlio_config} "
        "rviz:=true",
        source_cmd,
        os.path.join(result_dir, "fast_lio2_node_visual.log"),
    )

    print(f"Waiting {startup_wait} s for FAST-LIO2 + RViz startup...")
    time.sleep(startup_wait)

    run_bag(
        cloud_mode="fastlio2",
        include_topics=[
            "/livox/lidar",
            "/livox/imu",
            "/fixposition/odometry_enu",
            "/vector_robot_controller/odom",
        ],
        result_dir=result_dir,
        source_cmd=source_cmd,
        log_name="bag_fast_lio2.log",
    )

    stop_process(method, "FAST-LIO2 + RViz", timeout=15)


def run_kiss_visual(result_dir, source_cmd, startup_wait):
    print("\n==============================")
    print("RUN 3: KISS-ICP live with visualization")
    print("==============================")

    static_tf = run_shell(
        "ros2 run tf2_ros static_transform_publisher "
        "0 0 0 0 0 0 base_link livox_lidar",
        source_cmd,
        os.path.join(result_dir, "kiss_static_tf.log"),
    )

    time.sleep(2)

    method = run_shell(
        "ros2 launch kiss_icp odometry.launch.py "
        "topic:=/livox/lidar "
        "visualize:=true "
        "use_sim_time:=false "
        "base_frame:=base_link "
        "lidar_odom_frame:=map "
        "publish_odom_tf:=true "
        "invert_odom_tf:=false",
        source_cmd,
        os.path.join(result_dir, "kiss_node_visual.log"),
    )

    print(f"Waiting {startup_wait} s for KISS + visualization startup...")
    time.sleep(startup_wait)

    run_bag(
        cloud_mode="raw",
        include_topics=[
            "/livox/lidar",
            "/fixposition/odometry_enu",
            "/vector_robot_controller/odom",
        ],
        result_dir=result_dir,
        source_cmd=source_cmd,
        log_name="bag_kiss.log",
    )

    stop_process(method, "KISS-ICP + visualization", timeout=15)
    stop_process(static_tf, "KISS static TF", timeout=5)


def run_lio_sam_visual(result_dir, source_cmd, startup_wait):
    print("\n==============================")
    print("RUN 4: LIO-SAM live with its normal launch/RViz")
    print("==============================")

    method = run_shell(
        "ros2 launch lio_sam run.launch.py",
        source_cmd,
        os.path.join(result_dir, "lio_sam_node_visual.log"),
    )

    print(f"Waiting {startup_wait} s for LIO-SAM + RViz startup...")
    time.sleep(startup_wait)

    run_bag(
        cloud_mode="liosam",
        include_topics=[
            "/livox/lidar",
            "/livox/imu",
            "/fixposition/odometry_enu",
            "/vector_robot_controller/odom",
        ],
        result_dir=result_dir,
        source_cmd=source_cmd,
        log_name="bag_lio_sam.log",
    )

    stop_process(method, "LIO-SAM + RViz", timeout=20)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--project-dir", default=PROJECT_DIR)
    parser.add_argument("--max-dt", type=float, default=0.02)
    parser.add_argument("--min-matches", type=int, default=10)
    parser.add_argument("--fastlio-config", default="emmen_mid360.yaml")
    parser.add_argument("--fastlio-wait", type=int, default=20)
    parser.add_argument("--kiss-wait", type=int, default=12)
    parser.add_argument("--liosam-wait", type=int, default=30)
    parser.add_argument("--no-wheel", action="store_true")
    args = parser.parse_args()

    project_dir = os.path.expanduser(args.project_dir)
    source_cmd = make_source_cmd(project_dir)

    result_dir = os.path.join(
        project_dir,
        "analysis_results",
        "visual_all_best_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),
    )
    os.makedirs(result_dir, exist_ok=True)

    print(f"Project directory: {project_dir}")
    print(f"Result directory:  {result_dir}")
    print(f"Analysis max_dt:   {args.max_dt}")
    print(f"FAST-LIO2 config:  {args.fastlio_config}")
    print("Visualization mode: ON")

    cleanup_methods_only()

    include_wheel_arg = "" if args.no_wheel else "--include-wheel"

    analysis_cmd = (
        "python3 localization_analysis_all_rich.py "
        f"--out-dir {result_dir} "
        f"--max-dt {args.max_dt} "
        f"--min-matches {args.min_matches} "
        f"{include_wheel_arg}"
    )

    analysis = run_shell(
        analysis_cmd,
        source_cmd,
        os.path.join(result_dir, "analysis_all_rich.log"),
    )

    time.sleep(5)

    try:
        run_fast_lio1_bag_only(result_dir, source_cmd)
        cleanup_methods_only()

        run_fast_lio2_visual(
            result_dir=result_dir,
            source_cmd=source_cmd,
            fastlio_config=args.fastlio_config,
            startup_wait=args.fastlio_wait,
        )
        cleanup_methods_only()

        run_kiss_visual(
            result_dir=result_dir,
            source_cmd=source_cmd,
            startup_wait=args.kiss_wait,
        )
        cleanup_methods_only()

        run_lio_sam_visual(
            result_dir=result_dir,
            source_cmd=source_cmd,
            startup_wait=args.liosam_wait,
        )
        cleanup_methods_only()

    finally:
        print("\nStopping analysis and writing final visual benchmark report...")
        stop_process(analysis, "analysis_all_rich", sig=signal.SIGINT, timeout=30)

    print("\n==============================")
    print("DONE")
    print("==============================")
    print(f"Report folder:\n{result_dir}")
    print("\nOpen report:")
    print(f"less {result_dir}/statistics.txt")
    print(f"less {result_dir}/mini_report.md")
    print(f"less {result_dir}/all_methods_summary.md")


if __name__ == "__main__":
    main()
