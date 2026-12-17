#!/usr/bin/env python3
import os, math, csv, argparse
from dataclasses import dataclass
from datetime import datetime
from collections import defaultdict

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

TOPIC_FIX = '/fixposition/odometry_enu'
METHOD_TOPICS = {
    'FAST-LIO1_bag': '/fast_limo/odometry',
    'FAST-LIO2_live': '/fast_lio2/odometry',
    'KISS-ICP': '/kiss/odometry',
    'LIO-SAM': '/lio_sam/mapping/odometry',
    'Wheel_odom': '/vector_robot_controller/odom',
}

@dataclass
class PoseSample:
    t: float; x: float; y: float; z: float; yaw: float
    cov_x: float = math.nan; cov_y: float = math.nan; cov_z: float = math.nan

def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9

def yaw_from_quat(q):
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

def angle_diff(a,b):
    return math.atan2(math.sin(a-b), math.cos(a-b))

def odom_to_sample(msg):
    p=msg.pose.pose.position; q=msg.pose.pose.orientation; c=msg.pose.covariance
    return PoseSample(stamp_to_sec(msg.header.stamp), float(p.x), float(p.y), float(p.z), yaw_from_quat(q), float(c[0]), float(c[7]), float(c[14]))

def dedup(samples):
    d={}
    for s in samples: d[round(s.t,9)] = s
    return [d[k] for k in sorted(d)]

def sanitize(name):
    return name.lower().replace(' ','_').replace('-','_').replace('/','_').replace('+','plus')

def nearest_match(est, ref, max_dt):
    if not est or not ref: return []
    est=dedup(est); ref=dedup(ref)
    rt=np.array([s.t for s in ref])
    out=[]
    for s in est:
        i=np.searchsorted(rt, s.t)
        cand=[]
        if i < len(rt): cand.append(i)
        if i > 0: cand.append(i-1)
        if not cand: continue
        j=min(cand, key=lambda k: abs(rt[k]-s.t))
        dt=abs(rt[j]-s.t)
        if dt <= max_dt: out.append((s, ref[j], dt))
    return out

def xy(samples): return np.array([[s.x,s.y] for s in samples], dtype=float)

def align_2d(est_xy, ref_xy):
    me=est_xy.mean(axis=0); mr=ref_xy.mean(axis=0)
    X=est_xy-me; Y=ref_xy-mr
    H=X.T@Y
    U,_,Vt=np.linalg.svd(H)
    R=Vt.T@U.T
    if np.linalg.det(R)<0:
        Vt[-1,:]*=-1; R=Vt.T@U.T
    t=mr-R@me
    return (R@est_xy.T).T+t, R, t

def distance(ref_xy):
    if len(ref_xy)<2: return 0.0
    return float(np.sum(np.linalg.norm(np.diff(ref_xy,axis=0),axis=1)))

def compute_metrics(name, est_samples, fix_samples, max_dt, min_matches):
    matched=nearest_match(est_samples, fix_samples, max_dt)
    if len(matched)<min_matches: return None
    est=[m[0] for m in matched]; ref=[m[1] for m in matched]; dts=np.array([m[2] for m in matched])
    exy=xy(est); rxy=xy(ref)
    raw=np.sqrt(np.sum((exy-rxy)**2, axis=1))
    axy,R,_=align_2d(exy,rxy)
    e2=np.sqrt(np.sum((axy-rxy)**2,axis=1))
    dz=np.array([e.z-r.z for e,r in zip(est,ref)])
    e3=np.sqrt(e2**2 + dz**2)
    rot_yaw=math.atan2(R[1,0], R[0,0])
    ye=np.array([angle_diff(e.yaw+rot_yaw, r.yaw) for e,r in zip(est,ref)])
    t0=ref[0].t; times=np.array([r.t-t0 for r in ref])
    dist=distance(rxy)
    fix_cov=np.array([math.sqrt(max(r.cov_x,0)+max(r.cov_y,0)) if not math.isnan(r.cov_x) and not math.isnan(r.cov_y) else math.nan for r in ref])
    sigma=np.nanmedian(fix_cov)
    if math.isnan(sigma) or sigma<=0: sigma=0.25
    conf=np.clip(np.exp(-0.5*(e2/max(3*sigma,0.25))**2),0,1)
    return dict(name=name, matched_count=len(matched), times=times, est_xy=exy, est_aligned_xy=axy, ref_xy=rxy, err_2d=e2, err_3d=e3, yaw_err=ye, confidence=conf, fix_cov_xy=fix_cov, dt=dts,
        rmse_2d_raw=float(np.sqrt(np.mean(raw**2))), mae_2d_raw=float(np.mean(raw)), p95_2d_raw=float(np.percentile(raw,95)), max_2d_raw=float(np.max(raw)),
        rmse_2d=float(np.sqrt(np.mean(e2**2))), rmse_3d=float(np.sqrt(np.mean(e3**2))), mae_2d=float(np.mean(e2)), median_2d=float(np.median(e2)), p95_2d=float(np.percentile(e2,95)), max_2d=float(np.max(e2)), yaw_rmse_deg=float(math.degrees(np.sqrt(np.mean(ye**2)))), mean_confidence=float(np.mean(conf)), min_confidence=float(np.min(conf)), duration=float(times[-1]-times[0]) if len(times)>1 else 0.0, distance=dist, drift_percentage=float((np.sqrt(np.mean(e2**2))/dist*100) if dist>0 else math.nan), mean_time_diff=float(np.mean(dts)))

class Analyzer(Node):
    def __init__(self, out_dir, max_dt, min_matches, include_wheel):
        super().__init__('localization_analysis_all_rich')
        self.out_dir=out_dir; self.max_dt=max_dt; self.min_matches=min_matches; self.include_wheel=include_wheel
        os.makedirs(out_dir, exist_ok=True)
        self.fix=[]; self.samples=defaultdict(list); self.seen=defaultdict(set)
        be=QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=200)
        rel=QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=200)
        # Subscribe to all with both QoS. Deduplication removes double receives.
        self.create_subscription(Odometry, TOPIC_FIX, self.cb('Fixposition'), be)
        self.create_subscription(Odometry, TOPIC_FIX, self.cb('Fixposition'), rel)
        for name,topic in METHOD_TOPICS.items():
            if name=='Wheel_odom' and not include_wheel: continue
            self.create_subscription(Odometry, topic, self.cb(name), be)
            self.create_subscription(Odometry, topic, self.cb(name), rel)
        self.create_timer(5.0, self.status)
        self.get_logger().info('Rich all-method analyzer started with BEST_EFFORT + RELIABLE subscriptions')
        self.get_logger().info(f'Output: {out_dir}')
    def cb(self,name):
        def _cb(msg):
            s=odom_to_sample(msg); k=round(s.t,9)
            if k in self.seen[name]: return
            self.seen[name].add(k)
            if name=='Fixposition': self.fix.append(s)
            else: self.samples[name].append(s)
        return _cb
    def status(self):
        parts=[f'Fixposition={len(self.fix)}']
        for n in METHOD_TOPICS:
            if n=='Wheel_odom' and not self.include_wheel: continue
            parts.append(f'{n}={len(self.samples[n])}')
        self.get_logger().info('Samples: ' + ' | '.join(parts))
    def finalize(self):
        self.fix=dedup(self.fix)
        results=[]; failed=[]; counts={'Fixposition':len(self.fix)}
        for n in METHOD_TOPICS:
            if n=='Wheel_odom' and not self.include_wheel: continue
            self.samples[n]=dedup(self.samples[n]); counts[n]=len(self.samples[n])
            r=compute_metrics(n,self.samples[n],self.fix,self.max_dt,self.min_matches)
            if r: results.append(r); save_matched_csv(r,self.out_dir,f'{sanitize(n)}_matched.csv')
            else: failed.append(n)
        results=sorted(results,key=lambda r:r['rmse_2d'])
        if results:
            make_plots(results,self.out_dir); save_summary_csv(results,self.out_dir); save_stats(results,failed,self.out_dir); save_reports(results,failed,counts,self.out_dir,self.max_dt)
            raw={'Fixposition':self.fix}; raw.update({n:self.samples[n] for n in METHOD_TOPICS if not (n=='Wheel_odom' and not self.include_wheel)})
            save_diagnostics([signal_diag(n,s) for n,s in raw.items()], self.out_dir); make_diag_plots(raw,self.out_dir)
        print('\nFINAL RANKING')
        for r in results: print(f"{r['name']:18s} 2D={r['rmse_2d']:.4f}m  3D={r['rmse_3d']:.4f}m  matches={r['matched_count']}")
        if failed: print('No usable result:', ', '.join(failed))
        print(f'\nSaved in: {self.out_dir}')

def save_matched_csv(r,out,fn):
    with open(os.path.join(out,fn),'w',newline='') as f:
        w=csv.writer(f); w.writerow(['time_s','ref_x','ref_y','est_x_aligned','est_y_aligned','error_2d_m','confidence','fixposition_sigma_xy_m','time_diff_s'])
        for i in range(len(r['times'])):
            w.writerow([r['times'][i],r['ref_xy'][i,0],r['ref_xy'][i,1],r['est_aligned_xy'][i,0],r['est_aligned_xy'][i,1],r['err_2d'][i],r['confidence'][i],r['fix_cov_xy'][i],r['dt'][i]])

def make_plots(results,out):
    plt.figure(figsize=(10,8)); first=True
    for r in results:
        if first: plt.plot(r['ref_xy'][:,0],r['ref_xy'][:,1],label='Fixposition reference'); first=False
        plt.plot(r['est_aligned_xy'][:,0],r['est_aligned_xy'][:,1],'--',label=r['name'])
    plt.axis('equal'); plt.xlabel('X [m]'); plt.ylabel('Y [m]'); plt.title('Trajectory comparison after 2D alignment'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'trajectory_comparison.png'),dpi=200); plt.close()
    plt.figure(figsize=(12,5))
    for r in results: plt.plot(r['times'],r['err_2d'],label=r['name'])
    plt.xlabel('Time [s]'); plt.ylabel('2D error [m]'); plt.title('2D position error over time'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'error_over_time.png'),dpi=200); plt.close()
    plt.figure(figsize=(12,5))
    for r in results: plt.plot(r['times'],r['confidence'],label=r['name'])
    plt.xlabel('Time [s]'); plt.ylabel('Confidence [0-1]'); plt.ylim(-0.05,1.05); plt.title('External confidence estimate'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'confidence_over_time.png'),dpi=200); plt.close()
    plt.figure(figsize=(12,5)); r=results[0]; plt.plot(r['times'],r['fix_cov_xy'],label='Fixposition horizontal sigma'); plt.xlabel('Time [s]'); plt.ylabel('Approx. horizontal sigma [m]'); plt.title('Fixposition reported uncertainty'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'fixposition_uncertainty.png'),dpi=200); plt.close()
    plt.figure(figsize=(9,5)); plt.bar([r['name'] for r in results],[r['rmse_2d'] for r in results]); plt.ylabel('2D RMSE [m]'); plt.title('Localization RMSE comparison'); plt.xticks(rotation=20,ha='right'); plt.grid(axis='y'); plt.tight_layout(); plt.savefig(os.path.join(out,'rmse_comparison.png'),dpi=200); plt.close()

def save_summary_csv(results,out):
    with open(os.path.join(out,'summary.csv'),'w',newline='') as f:
        w=csv.writer(f)
        for r in results:
            w.writerow([r['name'],'']); w.writerow(['Metric','Value'])
            for k,label in [('matched_count','Matched samples'),('duration','Duration [s]'),('distance','Distance [m]'),('rmse_2d','2D RMSE [m]'),('rmse_3d','3D RMSE [m]'),('rmse_2d_raw','RAW RMSE 2D [m]'),('mae_2d_raw','RAW MAE 2D [m]'),('p95_2d_raw','RAW P95 2D [m]'),('max_2d_raw','RAW Max Error 2D [m]'),('mae_2d','2D MAE [m]'),('median_2d','2D median error [m]'),('p95_2d','2D 95th percentile error [m]'),('max_2d','2D max error [m]'),('yaw_rmse_deg','Yaw RMSE [deg]'),('mean_confidence','Mean confidence'),('min_confidence','Minimum confidence'),('drift_percentage','RMSE / distance [%]'),('mean_time_diff','Mean time sync diff [s]')]: w.writerow([label,r[k]])
            w.writerow([])
    with open(os.path.join(out,'ranked_summary.csv'),'w',newline='') as f:
        w=csv.writer(f); w.writerow(['rank','method','rmse_2d_m','rmse_3d_m','mae_2d_m','p95_2d_m','max_2d_m','yaw_rmse_deg','mean_confidence','matched_samples','mean_time_sync_diff_s'])
        for i,r in enumerate(results,1): w.writerow([i,r['name'],r['rmse_2d'],r['rmse_3d'],r['mae_2d'],r['p95_2d'],r['max_2d'],r['yaw_rmse_deg'],r['mean_confidence'],r['matched_count'],r['mean_time_diff']])

def save_stats(results,failed,out):
    with open(os.path.join(out,'statistics.txt'),'w') as f:
        f.write('Localization Analysis Report\n============================\n\n')
        f.write(f'Reference trajectory: {TOPIC_FIX}\n\n')
        f.write('Important note: Fixposition is a fused GNSS/INS odometry output, not raw GPS. Confidence is externally estimated from agreement with Fixposition.\n\n')
        for r in results:
            f.write(f"{r['name']}\n{'-'*len(r['name'])}\n")
            f.write(f"Matched samples: {r['matched_count']}\nDuration: {r['duration']:.2f} s\nDistance traveled: {r['distance']:.2f} m\n")
            f.write(f"RAW 2D RMSE: {r['rmse_2d_raw']:.4f} m\n2D RMSE: {r['rmse_2d']:.4f} m\n3D RMSE: {r['rmse_3d']:.4f} m\n2D MAE: {r['mae_2d']:.4f} m\n2D P95: {r['p95_2d']:.4f} m\n2D max: {r['max_2d']:.4f} m\nYaw RMSE: {r['yaw_rmse_deg']:.4f} deg\nMean confidence: {r['mean_confidence']:.4f}\nMean time sync difference: {r['mean_time_diff']:.4f} s\n\n")
        if failed: f.write('Methods without usable result:\n'+'\n'.join(failed)+'\n')

def save_reports(results,failed,counts,out,max_dt):
    for fn in ['all_methods_summary.md','mini_report.md']:
        with open(os.path.join(out,fn),'w') as f:
            f.write('# All-method localization benchmark\n\n')
            f.write(f'Generated: {datetime.now():%Y-%m-%d %H:%M:%S}\n\nReference: `{TOPIC_FIX}`\n\nTimestamp matching tolerance: `{max_dt:.3f} s`\n\n')
            f.write('| Rank | Method | 2D RMSE [m] | 3D RMSE [m] | MAE [m] | P95 [m] | Max [m] | Yaw RMSE [deg] | Matched samples |\n|---:|---|---:|---:|---:|---:|---:|---:|---:|\n')
            for i,r in enumerate(results,1): f.write(f"| {i} | {r['name']} | {r['rmse_2d']:.4f} | {r['rmse_3d']:.4f} | {r['mae_2d']:.4f} | {r['p95_2d']:.4f} | {r['max_2d']:.4f} | {r['yaw_rmse_deg']:.2f} | {r['matched_count']} |\n")
            f.write('\n## Sample counts\n\n| Topic/method | Samples |\n|---|---:|\n')
            for n,c in counts.items(): f.write(f'| {n} | {c} |\n')
            if failed:
                f.write('\n## Methods without usable results\n\n')
                for n in failed: f.write(f'- `{n}`\n')
            f.write('\n## Generated files\n\n- `summary.csv`\n- `ranked_summary.csv`\n- `statistics.txt`\n- `trajectory_comparison.png`\n- `error_over_time.png`\n- `confidence_over_time.png`\n- `fixposition_uncertainty.png`\n- `rmse_comparison.png`\n- `z_over_time_diagnostic.png`\n- `speed_over_time_diagnostic.png`\n- `signal_diagnostics.csv`\n- per-method `*_matched.csv` files\n')

def signal_diag(name,samples):
    samples=dedup(samples)
    if len(samples)<3: return None
    t=np.array([s.t for s in samples]); x=np.array([s.x for s in samples]); y=np.array([s.y for s in samples]); z=np.array([s.z for s in samples])
    dt=np.diff(t); dx=np.diff(x); dy=np.diff(y); dz=np.diff(z); valid=dt>1e-6
    sp3=np.zeros_like(dt); spxy=np.zeros_like(dt); sp3[valid]=np.sqrt(dx[valid]**2+dy[valid]**2+dz[valid]**2)/dt[valid]; spxy[valid]=np.sqrt(dx[valid]**2+dy[valid]**2)/dt[valid]
    return {'name':name,'samples':len(samples),'duration_s':float(t[-1]-t[0]),'mean_rate_hz':float(1/np.mean(dt[valid])) if np.any(valid) else math.nan,'median_dt_s':float(np.median(dt[valid])) if np.any(valid) else math.nan,'max_dt_gap_s':float(np.max(dt)),'max_speed_3d_mps':float(np.max(sp3)),'p95_speed_3d_mps':float(np.percentile(sp3,95)),'max_speed_xy_mps':float(np.max(spxy)),'max_z_jump_m':float(np.max(np.abs(dz))),'p95_z_abs_m':float(np.percentile(np.abs(z),95)),'min_z_m':float(np.min(z)),'max_z_m':float(np.max(z)),'max_xy_jump_m':float(np.max(np.sqrt(dx**2+dy**2))),'large_z_jumps_count':int(np.sum(np.abs(dz)>1.0)),'large_speed_count':int(np.sum(sp3>3.0))}

def save_diagnostics(diags,out):
    with open(os.path.join(out,'signal_diagnostics.csv'),'w',newline='') as f:
        w=csv.writer(f); w.writerow(['Method','Metric','Value'])
        for d in diags:
            if not d: continue
            n=d['name']
            for k,v in d.items():
                if k!='name': w.writerow([n,k,v])

def make_diag_plots(raw,out):
    plt.figure(figsize=(12,5))
    for n,s in raw.items():
        s=dedup(s)
        if len(s)<2: continue
        t0=s[0].t; plt.plot([a.t-t0 for a in s],[a.z for a in s],label=n)
    plt.xlabel('Time [s]'); plt.ylabel('Z [m]'); plt.title('Z trajectory / height drift diagnostic'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'z_over_time_diagnostic.png'),dpi=200); plt.close()
    plt.figure(figsize=(12,5))
    for n,s in raw.items():
        s=dedup(s)
        if len(s)<3: continue
        t=np.array([a.t for a in s]); x=np.array([a.x for a in s]); y=np.array([a.y for a in s]); z=np.array([a.z for a in s]); dt=np.diff(t); valid=dt>1e-6; speed=np.zeros_like(dt); speed[valid]=np.sqrt(np.diff(x)[valid]**2+np.diff(y)[valid]**2+np.diff(z)[valid]**2)/dt[valid]; plt.plot(t[1:]-t[0],speed,label=n)
    plt.xlabel('Time [s]'); plt.ylabel('Estimated speed [m/s]'); plt.title('Velocity spike diagnostic'); plt.legend(); plt.grid(True); plt.tight_layout(); plt.savefig(os.path.join(out,'speed_over_time_diagnostic.png'),dpi=200); plt.close()

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--out-dir',default=None); p.add_argument('--base-out-dir',default='analysis_results'); p.add_argument('--max-dt',type=float,default=0.05); p.add_argument('--min-matches',type=int,default=10); p.add_argument('--include-wheel',action='store_true')
    a=p.parse_args(); out=a.out_dir or os.path.join(a.base_out_dir, f'run_{datetime.now():%Y%m%d_%H%M%S}')
    rclpy.init(); node=Analyzer(out,a.max_dt,a.min_matches,a.include_wheel)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.finalize(); node.destroy_node();
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
