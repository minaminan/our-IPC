#!/usr/bin/env python3
"""Read-only multi-pose gravity diagnosis; no level table or radio is required.

For each stationary pose, fit R_world_marker * C_marker_body * accel_body = g_world.
This separates a fixed marker/body rotation from a tilted world vertical under
an explicit calibrated-accelerometer assumption. Several nonparallel poses are
required. Results are diagnostic candidates only; no parameters are written.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def fit_directions(marker_quaternions, acceleration):
    rotations = Rotation.from_quat(marker_quaternions)
    acc = np.asarray(acceleration, dtype=float)
    acc = acc / np.linalg.norm(acc, axis=1)[:, None]

    def residual(x):
        # Gravity direction in the *reported world*, not assumed world +Z.
        gravity = np.r_[x[3:], 1.]
        gravity /= np.linalg.norm(gravity)
        return (rotations.apply(Rotation.from_rotvec(x[:3]).apply(acc))-gravity).ravel()

    result = least_squares(residual, np.zeros(5), loss='soft_l1', f_scale=.01,
                           max_nfev=1000)
    singular = np.linalg.svd(result.jac, compute_uv=False)
    transform = Rotation.from_rotvec(result.x[:3])
    gravity = np.r_[result.x[3:], 1.]
    gravity /= np.linalg.norm(gravity)
    predicted = rotations.apply(transform.apply(acc))
    angles = np.degrees(np.arccos(np.clip(predicted @ gravity, -1, 1)))
    return result.success, transform, gravity, singular, angles


def diagnose_poses(poses):
    report = {'pose_count': len(poses), 'fit_identifiable': False,
              'ready_to_apply': False, 'rejection_reasons': [],
              'assumptions': ['Accelerometer axes correspond to the body rates used by the controller.',
                              'Stationary acceleration is dominated by gravity; unknown accelerometer bias/scale is not calibrated here.',
                              'One constant marker/body rotation and one world gravity vector apply to all poses.'],
              'note': 'Diagnostic only. No firmware, ROS parameter, coordinate transform or flight acceptance is changed.'}
    if len(poses) < 6:
        report['rejection_reasons'].append('至少需要6个不同静止姿态；同一姿态录得更久不能增加可辨识性')
        return report
    q = np.array([p['marker_quaternion_xyzw'] for p in poses])
    acc = np.array([p['acceleration_g'] for p in poses])
    if (not np.isfinite(q).all() or not np.isfinite(acc).all()
            or np.any(abs(np.linalg.norm(q, axis=1)-1) > .01)
            or np.any(np.linalg.norm(acc, axis=1) < .8)):
        report['rejection_reasons'].append('输入姿态/加速度无效')
        return report
    # The public function must enforce distinct poses too. The bag extractor
    # normally does this, but manually supplied group medians could otherwise
    # pass the count using repeated level poses and yield a misleading fit.
    rotations = Rotation.from_quat(q)
    independent = []
    for i, rotation in enumerate(rotations):
        if all(np.degrees((rotation.inv()*rotations[j]).magnitude()) >= 15
               for j in independent):
            independent.append(i)
    report['independent_pose_count'] = len(independent)
    if len(independent) < 6:
        report['rejection_reasons'].append(
            '输入包含重复或相近姿态：至少6种需彼此相差15°，当前只有%d种' % len(independent))
        return report
    success, c, gravity, singular, errors = fit_directions(q, acc)
    condition = float(singular[0]/singular[-1]) if singular[-1] > 1e-12 else None
    report.update(jacobian_singular_values=singular.tolist(), jacobian_condition=condition,
                  fit_residual_deg=errors.tolist())
    # A set of only yaw rotations cannot determine the full frame transform.
    if not success or condition is None or condition > 50:
        report['rejection_reasons'].append('姿态激励不足或拟合未收敛；需要绕不同轴倾斜，不能只转yaw')
        return report
    held_out, transform_changes = [], []
    for i in range(len(poses)):
        keep = np.arange(len(poses)) != i
        ok, cc, gg, ss, _ = fit_directions(q[keep], acc[keep])
        if not ok or ss[-1] < 1e-8 or ss[0]/ss[-1] > 100:
            report['rejection_reasons'].append('留一姿态验证退化，需要更多不同轴的静止姿态')
            return report
        v = Rotation.from_quat(q[i]).apply(cc.apply(acc[i]/np.linalg.norm(acc[i])))
        held_out.append(float(np.degrees(np.arccos(np.clip(v @ gg, -1, 1)))))
        transform_changes.append(float(np.degrees((c.inv()*cc).magnitude())))
    report.update(held_out_error_deg=held_out, held_out_transform_change_deg=transform_changes)
    if max(errors) > 1. or max(held_out) > 1. or max(transform_changes) > 1.:
        report['rejection_reasons'].append('固定变换不能一致解释各姿态（残差/留出误差/变换变化>1°）；先查遮挡、加速度偏置或机架/标记移动')
        return report
    report.update(fit_identifiable=True,
                  candidate_marker_from_body_quaternion_xyzw=c.as_quat().tolist(),
                  candidate_marker_from_body_rpy_deg=c.as_euler('xyz', degrees=True).tolist(),
                  candidate_world_gravity_unit=gravity.tolist(),
                  candidate_world_vertical_tilt_deg=float(np.degrees(np.arccos(np.clip(gravity[2], -1, 1)))),
                  transform_definition='R_world_body = R_world_marker * C_marker_body; rotation composes on the right, not componentwise Euler subtraction')
    return report


def extract_poses(path, window=5., log_gap_max_s=1.0):
    import rosbag
    odom, imu, gyro, armed = [], [], [], []
    with rosbag.Bag(path) as bag:
        start = bag.get_start_time()
        for topic, m, stamp in bag.read_messages(topics=[
                '/mocap/odom', '/cf2/imu_diag', '/cf2/rate_diag', '/cf2/supervisor']):
            t = stamp.to_sec()-start
            if topic == '/mocap/odom':
                q=m.pose.pose.orientation
                odom.append([t,q.x,q.y,q.z,q.w])
            elif topic == '/cf2/imu_diag' and len(m.values)==3:
                imu.append([t,*m.values])
            elif topic == '/cf2/rate_diag' and len(m.values)==6:
                gyro.append([t,*m.values[3:6]])
            elif topic == '/cf2/supervisor' and len(m.values)==1:
                armed.append(bool(int(m.values[0]) & 2))
    if not odom or not imu or not gyro:
        raise ValueError('需要 /mocap/odom、/cf2/imu_diag、/cf2/rate_diag')
    o, a, g = (np.asarray(x) for x in (odom,imu,gyro))
    if not all(np.isfinite(x).all() for x in (o,a,g)) or np.any(abs(np.linalg.norm(o[:,1:],axis=1)-1)>.05):
        raise ValueError('非有限数据或非法四元数，先检查输入')
    candidates=[]
    rejection_counts={key:0 for key in (
        'insufficient_samples','telemetry_or_mocap_gap','gyro_motion',
        'mocap_rotation_scatter','acceleration_norm','acceleration_direction_scatter')}
    # Sliding windows find stationary plateaus without assuming the user moved
    # on an exact timer. Each distinct orientation contributes once, equally.
    # This is a read-only calibration *diagnostic*: when mocap is continuous
    # and proves the whole 5 s window stationary, sparse inertial radio logs
    # can still provide a static gravity direction. Their gaps remain reported
    # and must not be mistaken for flight-ready link quality or for passing the
    # independent 0.35 s ground acceptance check.
    for lo in np.arange(max(o[0,0],a[0,0],g[0,0]), min(o[-1,0],a[-1,0],g[-1,0])-window, 1.):
        oo, aa, gg = (x[(x[:,0]>=lo)&(x[:,0]<lo+window)] for x in (o,a,g))
        if len(oo)<100 or len(aa)<20 or len(gg)<20:
            rejection_counts['insufficient_samples']+=1
            continue
        gaps=[float(np.diff(x[:,0]).max()) for x in (oo,aa,gg)]
        bad_gap = gaps[0]>.1 or max(gaps[1:])>log_gap_max_s
        if bad_gap:
            rejection_counts['telemetry_or_mocap_gap']+=1
        bad_motion = max(np.linalg.norm(gg[:,1:],axis=1))>3
        if bad_motion:
            rejection_counts['gyro_motion']+=1
        rotations=Rotation.from_quat(oo[:,1:]);center=rotations.mean()
        scatter=np.degrees((center.inv()*rotations).magnitude())
        norms=np.linalg.norm(aa[:,1:],axis=1)
        bad_rotation = np.percentile(scatter,90)>.3 or max(scatter)>1
        if bad_rotation:
            rejection_counts['mocap_rotation_scatter']+=1
        bad_norm = np.any(abs(norms-1)>.03)
        if bad_norm:
            rejection_counts['acceleration_norm']+=1
        acc=np.median(aa[:,1:],axis=0)
        acc_length = np.linalg.norm(acc)
        if np.any(norms < 1e-8) or acc_length < 1e-8:
            dispersion=np.array([180.])
            bad_direction=True
        else:
            direction=aa[:,1:]/norms[:,None]
            dispersion=np.degrees(np.arccos(np.clip(direction @ (acc/acc_length), -1, 1)))
            bad_direction = np.percentile(dispersion,90)>.3
        if bad_direction:
            rejection_counts['acceleration_direction_scatter']+=1
        if any((bad_gap,bad_motion,bad_rotation,bad_norm,bad_direction)):
            continue
        candidates.append({'start_s':float(lo),'end_s':float(lo+window),
                           'marker_quaternion_xyzw':center.as_quat().tolist(),
                           'acceleration_g':acc.tolist(),
                           'mocap_scatter_p90_deg':float(np.percentile(scatter,90)),
                           'accel_scatter_p90_deg':float(np.percentile(dispersion,90)),
                           'samples_odom_accel_gyro':[len(oo),len(aa),len(gg)],
                           'max_gaps_odom_accel_gyro_s':gaps})
    poses=[]
    # Prefer the most stationary window for each orientation; no repeated copies
    # of one pose can turn a rank-deficient dataset into a calibration.
    for row in sorted(candidates,key=lambda p:p['mocap_scatter_p90_deg']+p['accel_scatter_p90_deg']):
        rotation=Rotation.from_quat(row['marker_quaternion_xyzw'])
        if all(np.degrees((rotation.inv()*Rotation.from_quat(p['marker_quaternion_xyzw'])).magnitude())>=15 for p in poses):
            poses.append(row)
    return poses, {'bag':str(Path(path).resolve()),'stationary_window_candidates':len(candidates),
                   'window_rejection_counts':rejection_counts,
                   'rejection_count_note': '每类分别计数，同一个5秒窗口可同时因多个原因被拒绝，不能把计数相加当总窗口数',
                   'max_log_gap_allowed_for_static_diagnosis_s': log_gap_max_s,
                   'log_gap_limit_note': '仅在整段mocap连续且静止时用于只读重力方向估计；不是飞行日志连续性验收，原0.35秒地面验收门限未修改',
                   'armed_observed':any(armed) if armed else None,
                   'supervisor_samples':len(armed),
                   'sample_selection_note':'Windows chosen for stationary calibration excitation, not replacements for the fixed 20-35s acceptance baseline.'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--output')
    args=parser.parse_args()
    poses, source = extract_poses(args.bag)
    report=diagnose_poses(poses)
    report.update(source=source,selected_poses=poses)
    if source['armed_observed'] is not False or source['supervisor_samples']<10:
        report['fit_identifiable']=False
        report['rejection_reasons'].append('缺少足够DISARM证据或观察到ARM；本工具仅分析拆桨静置数据')
        for key in list(report):
            if key.startswith('candidate_'):
                del report[key]
    text=json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)
    print(text)
    if args.output:
        Path(args.output).write_text(text+'\n')

if __name__=='__main__':main()
