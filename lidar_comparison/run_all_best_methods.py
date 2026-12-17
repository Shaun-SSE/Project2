#!/usr/bin/env python3
import datetime, os, signal, subprocess, time
PROJECT_DIR=os.path.expanduser('~/proj2_ws/Project2')
RESULT_DIR=os.path.join(PROJECT_DIR,'analysis_results','all_best_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
SOURCE_CMD=f"cd {PROJECT_DIR} && source /opt/ros/jazzy/setup.bash && source install/setup.bash && "

def run_shell(cmd,log=None):
    full=SOURCE_CMD+cmd
    fh=open(log,'w') if log else None
    return subprocess.Popen(full,shell=True,executable='/bin/bash',stdout=fh or subprocess.DEVNULL,stderr=subprocess.STDOUT,preexec_fn=os.setsid)

def stop(proc,name='process',timeout=10):
    if not proc or proc.poll() is not None: return
    print(f'Stopping {name}...')
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT); proc.wait(timeout=timeout)
    except Exception:
        try: os.killpg(os.getpgid(proc.pid), signal.SIGTERM); proc.wait(timeout=5)
        except Exception:
            try: os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception: pass

def cleanup():
    print('Cleaning method/bag processes only...')
    subprocess.run("pkill -f rviz2 || true; pkill -f lio_sam || true; pkill -f fast_lio || true; pkill -f kiss || true; pkill -f ekf_node || true; pkill -f bag_republisher.py || true; rm -f /dev/shm/fastrtps_* || true",shell=True,executable='/bin/bash')
    time.sleep(4)

def run_bag(mode,topics,log):
    cmd='python3 bag_republisher.py --cloud-mode '+mode+' --include '+' '.join(topics)
    print(f'Running bag: {mode}')
    p=run_shell(cmd,os.path.join(RESULT_DIR,log)); p.wait(); print('Bag finished')

def fast_lio1_bag():
    print('\nRUN 1: FAST-LIO1 from bag')
    run_bag('raw',['/fast_limo/odometry','/fixposition/odometry_enu'],'bag_fast_lio1.log')

def fast_lio2():
    print('\nRUN 2: FAST-LIO2 live')
    m=run_shell('ros2 launch fast_lio mapping.launch.py config_file:=emmen_mid360.yaml rviz:=false',os.path.join(RESULT_DIR,'fast_lio2_node.log'))
    time.sleep(10)
    run_bag('fastlio2',['/livox/lidar','/livox/imu','/fixposition/odometry_enu','/vector_robot_controller/odom'],'bag_fast_lio2.log')
    stop(m,'FAST-LIO2')

def kiss():
    print('\nRUN 3: KISS-ICP live')
    tf=run_shell('ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link livox_lidar',os.path.join(RESULT_DIR,'kiss_static_tf.log'))
    m=run_shell('ros2 launch kiss_icp odometry.launch.py topic:=/livox/lidar visualize:=false use_sim_time:=false base_frame:=base_link lidar_odom_frame:=map publish_odom_tf:=true invert_odom_tf:=false',os.path.join(RESULT_DIR,'kiss_node.log'))
    time.sleep(8)
    run_bag('raw',['/livox/lidar','/fixposition/odometry_enu','/vector_robot_controller/odom'],'bag_kiss.log')
    stop(m,'KISS-ICP'); stop(tf,'KISS static TF')

def liosam():
    print('\nRUN 4: LIO-SAM live')
    m=run_shell('ros2 launch lio_sam run.launch.py',os.path.join(RESULT_DIR,'lio_sam_node.log'))
    time.sleep(15)
    subprocess.run('pkill -f rviz2 || true',shell=True,executable='/bin/bash')
    time.sleep(2)
    run_bag('liosam',['/livox/lidar','/livox/imu','/fixposition/odometry_enu','/vector_robot_controller/odom'],'bag_lio_sam.log')
    stop(m,'LIO-SAM')

def main():
    os.makedirs(RESULT_DIR,exist_ok=True); print('Result directory:',RESULT_DIR)
    cleanup()
    analysis=run_shell(f'python3 localization_analysis_all_rich.py --out-dir {RESULT_DIR} --max-dt 0.05 --min-matches 10 --include-wheel',os.path.join(RESULT_DIR,'analysis_all_rich.log'))
    time.sleep(4)
    try:
        fast_lio1_bag(); cleanup()
        fast_lio2(); cleanup()
        kiss(); cleanup()
        liosam(); cleanup()
    finally:
        print('Stopping analysis...'); stop(analysis,'analysis_all_rich',timeout=20)
    print('\nDONE')
    print('Report folder:',RESULT_DIR)
    print('Open:',f'less {RESULT_DIR}/mini_report.md')
if __name__=='__main__': main()
