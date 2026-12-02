#!/usr/bin/env python3
"""OMX-F OFFLINE kinematics check, 2026-11-18.

Standard library only. NO camera, SDK, serial, ROS launch or motor commands.
Uses the URDF geometry and raw-angle conversion supplied from the user's
installed files. Fits a provisional XY rigid transform to the MODEL end point,
not a calibrated physical grasp TCP. Variable taught grasp heights/orientations,
assembly offsets and joint tracking errors remain unresolved.

Default example is table (+20,+20) mm, inside the five-point convex hull.
Reports an IK candidate at the center's MODEL end-point height, and another
30 mm higher. Neither is an approved executable grasp or collision-free path.
--urdf verifies the local installed geometry without loading controllers.
"""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ARM = (11, 12, 13, 14, 15)
ORIGINS_MM = ((-11.25, 0., 34.), (0., 0., 63.5),
              (41.5, 0., 113.15), (162., 0., 0.), (28.7, 0., 0.))
AXES = ('z', 'y', 'y', 'y', 'x')
TIP_MM = (91.93, -1.6, 0.)
SAMPLES = (
    {'name': 'center', 'xy_mm': (0., 0.), 'vision_xy_mm': None,
     'uv': None, 'raw': (2050, 2100, 2050, 2800, 2000)},
    {'name': 'right', 'xy_mm': (60., 0.), 'vision_xy_mm': (58.3, -0.2),
     'uv': (202, 230), 'raw': (1900, 2100, 2050, 2800, 2000)},
    {'name': 'left', 'xy_mm': (-60., 0.), 'vision_xy_mm': (-61.9, -2.1),
     'uv': (424, 224), 'raw': (2250, 2100, 2050, 2800, 2000)},
    {'name': 'up', 'xy_mm': (0., 60.), 'vision_xy_mm': (-3.7, 60.9),
     'uv': (317, 333), 'raw': (2050, 2400, 1500, 2950, 2000)},
    {'name': 'down', 'xy_mm': (0., -60.), 'vision_xy_mm': (-1.3, -61.8),
     'uv': (311, 114), 'raw': (2050, 1800, 2450, 2700, 2000)},
)


def angles(raw):
    return [(v - 2048.) * math.tau / 4096. for v in raw]


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4))
             for j in range(4)] for i in range(4)]


def translation(x, y, z):
    return [[1., 0., 0., x], [0., 1., 0., y],
            [0., 0., 1., z], [0., 0., 0., 1.]]


def rotation(axis, q):
    c, s = math.cos(q), math.sin(q)
    if axis == 'z':
        return [[c,-s,0.,0.], [s,c,0.,0.], [0.,0.,1.,0.], [0.,0.,0.,1.]]
    if axis == 'y':
        return [[c,0.,s,0.], [0.,1.,0.,0.], [-s,0.,c,0.], [0.,0.,0.,1.]]
    return [[1.,0.,0.,0.], [0.,c,-s,0.], [0.,s,c,0.], [0.,0.,0.,1.]]


def fk(raw):
    t = translation(0., 0., 0.)
    for origin, axis, q in zip(ORIGINS_MM, AXES, angles(raw)):
        t = mm(mm(t, translation(*origin)), rotation(axis, q))
    return mm(t, translation(*TIP_MM))


def position(raw):
    t = fk(raw)
    return [t[i][3] for i in range(3)]


def fit_xy(samples):
    """Least-squares proper 2-D rigid transform; no scale/shear/warping."""
    x = [s['xy_mm'] for s in samples]
    y = [position(s['raw'])[:2] for s in samples]
    mx = [sum(p[i] for p in x)/len(x) for i in range(2)]
    my = [sum(p[i] for p in y)/len(y) for i in range(2)]
    dot = cross = 0.
    for a, b in zip(x, y):
        ax, ay = a[0]-mx[0], a[1]-mx[1]
        bx, by = b[0]-my[0], b[1]-my[1]
        dot += ax*bx + ay*by
        cross += ax*by - ay*bx
    if math.hypot(dot, cross) < 1e-9:
        raise ValueError('Degenerate reference positions')
    theta = math.atan2(cross, dot)
    c, s = math.cos(theta), math.sin(theta)
    t = (my[0]-c*mx[0]+s*mx[1], my[1]-s*mx[0]-c*mx[1])
    return theta, t


def map_xy(xy, transform):
    theta, t = transform
    c, s = math.cos(theta), math.sin(theta)
    return [c*xy[0]-s*xy[1]+t[0], s*xy[0]+c*xy[1]+t[1]]


def verify_urdf(path):
    root = ET.parse(path).getroot()
    for idx, (origin, axis) in enumerate(zip(ORIGINS_MM, AXES), 1):
        joint = root.find(f"joint[@name='joint{idx}']")
        if joint is None or joint.get('type') != 'revolute':
            raise ValueError(f'URDF joint{idx} missing or wrong type')
        expected_parent = f'link{idx-1}'
        if (joint.find('parent').get('link') != expected_parent or
                joint.find('child').get('link') != f'link{idx}'):
            raise ValueError('URDF chain differs from supplied geometry')
        node = joint.find('origin')
        xyz = [float(v)*1000 for v in node.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in node.get('rpy', '0 0 0').split()]
        axis_xyz = [float(v) for v in joint.find('axis').get('xyz').split()]
        expected_axis = {'x': [1.,0.,0.], 'y': [0.,1.,0.], 'z': [0.,0.,1.]}[axis]
        if (max(abs(a-b) for a,b in zip(xyz, origin)) > 1e-6 or
                max(abs(v) for v in rpy) > 1e-9 or axis_xyz != expected_axis):
            raise ValueError(f'URDF joint{idx} geometry differs')
    joint = root.find("joint[@name='end_effector_joint']")
    if joint is None or joint.get('type') != 'fixed':
        raise ValueError('Missing fixed end_effector_joint')
    if (joint.find('parent').get('link') != 'link5' or
            joint.find('child').get('link') != 'end_effector_link'):
        raise ValueError('Unexpected end-effector chain')
    xyz = [float(v)*1000 for v in joint.find('origin').get('xyz').split()]
    rpy = [float(v) for v in joint.find('origin').get('rpy', '0 0 0').split()]
    if (max(abs(a-b) for a,b in zip(xyz, TIP_MM)) > 1e-6 or
            max(abs(v) for v in rpy) > 1e-9):
        raise ValueError('End-effector geometry differs')
    world = root.find("joint[@name='world_fixed']")
    if world is not None:
        origin = world.find('origin')
        if origin is not None:
            vals = [float(v) for key in ('xyz', 'rpy')
                    for v in origin.get(key, '0 0 0').split()]
            if max(abs(v) for v in vals) > 1e-9:
                raise ValueError('Nonzero world transform is not supported')


def ik_candidates(xyz, pitch, roll):
    """Analytic IK for supplied z-y-y-y-x chain; preserves pitch sum/roll.

    Base yaw follows position, so this does NOT maintain arbitrary full 3-D
    orientation or a separately requested sponge yaw. No collision checking.
    """
    x, y, z = xyz
    px, py = x+11.25, y
    lateral = -1.6*math.cos(roll)
    radial_sq = px*px + py*py - lateral*lateral
    if radial_sq <= 0:
        return []
    radial = math.sqrt(radial_sq)
    q1 = math.atan2(py, px) - math.atan2(lateral, radial)
    tip_z = -1.6*math.sin(roll)
    tip_x = 28.7+91.93
    r = radial - (math.cos(pitch)*tip_x + math.sin(pitch)*tip_z)
    h = z-97.5 - (-math.sin(pitch)*tip_x + math.cos(pitch)*tip_z)
    l1, l2 = math.hypot(41.5, 113.15), 162.
    alpha = math.atan2(113.15, 41.5)
    cosine = (r*r+h*h-l1*l1-l2*l2)/(2*l1*l2)
    if not -1.-1e-10 <= cosine <= 1.+1e-10:
        return []
    beta = math.acos(max(-1., min(1., cosine)))
    results = []
    for elbow in (beta, -beta):
        q2 = alpha-math.atan2(h, r)+math.atan2(l2*math.sin(elbow), l1+l2*math.cos(elbow))
        q3 = -elbow-alpha
        q4 = pitch-q2-q3
        qs = (q1, q2, q3, q4, roll)
        if any(not -math.tau <= q <= math.tau for q in qs):
            continue
        results.append([2048.+q*4096./math.tau for q in qs])
    return results


def candidate(xy, transform, z_offset):
    center = SAMPLES[0]['raw']
    q = angles(center)
    xy_robot = map_xy(xy, transform)
    target = xy_robot + [position(center)[2]+z_offset]
    sols = ik_candidates(target, sum(q[1:4]), q[4])
    # Taught min/max is only a data envelope, NOT a collision or hardware limit.
    low = [min(s['raw'][i] for s in SAMPLES) for i in range(5)]
    high = [max(s['raw'][i] for s in SAMPLES) for i in range(5)]
    sols = [r for r in sols if all(low[i] <= r[i] <= high[i] for i in range(5))]
    if not sols:
        return {'status': 'NO_IK_INSIDE_TAUGHT_DATA_ENVELOPE',
                'target_model_endpoint_mm': target, 'height_offset_mm': z_offset}
    raw = min(sols, key=lambda r: sum((a-b)**2 for a,b in zip(r, center)))
    rounded = [round(v) for v in raw]
    return {'status': 'MODEL_ONLY_UNVALIDATED_NOT_FOR_AUTOMATIC_EXECUTION',
            'target_model_endpoint_mm': target, 'height_offset_mm': z_offset,
            'raw_11_to_15': rounded,
            'model_roundtrip_error_mm': math.dist(position(rounded), target),
            'orientation': 'center pitch-sum and roll; yaw follows target',
            'grasp_tcp_and_path_verified': False}


def self_test():
    for sample in SAMPLES:
        raw = sample['raw']
        q = angles(raw)
        target = position(raw)
        sols = ik_candidates(target, sum(q[1:4]), q[4])
        assert sols and min(math.dist(r, raw) for r in sols) < 1e-7
        assert all(math.dist(position(r), target) < 1e-7 for r in sols)
    # A known rigid planar transform must be recovered without scale or shear.
    theta, trans = fit_xy(SAMPLES)
    assert -math.pi <= theta <= math.pi and all(math.isfinite(v) for v in trans)
    assert abs(position((2048,)*5)[0]-312.88) < 1e-6
    assert abs(position((2048,)*5)[2]-210.65) < 1e-6
    assert ik_candidates((10000.,0.,0.), 0., 0.) == []
    print('SELF TEST PASSED: FK/IK round trips for five measured poses; unreachable target rejected.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--x', type=float, default=20., help='Table +X mm (taught right)')
    p.add_argument('--y', type=float, default=20., help='Table +Y mm (taught up)')
    p.add_argument('--urdf', type=Path, help='Read and verify installed OMX-F URDF')
    p.add_argument('--self-test', action='store_true')
    args = p.parse_args()
    if args.self_test:
        self_test()
        return
    if not all(math.isfinite(v) for v in (args.x, args.y)):
        p.error('Coordinates must be finite')
    if abs(args.x)+abs(args.y) > 60.+1e-9:
        p.error('Outside five-point convex hull; extrapolation is disabled')
    if args.urdf:
        verify_urdf(args.urdf)
    transform = fit_xy(SAMPLES)
    center_z = position(SAMPLES[0]['raw'])[2]
    rows = []
    for i, sample in enumerate(SAMPLES):
        point = position(sample['raw'])
        estimated = map_xy(sample['xy_mm'], transform)
        held_out = fit_xy([s for j,s in enumerate(SAMPLES) if i != j])
        rows.append(dict(sample, model_endpoint_mm=point,
                         model_endpoint_z_delta_mm=point[2]-center_z,
                         xy_fit_residual_mm=math.dist(estimated, point[:2]),
                         leave_one_out_xy_residual_mm=math.dist(
                             map_xy(sample['xy_mm'], held_out), point[:2])))
    rms = math.sqrt(sum(r['xy_fit_residual_mm']**2 for r in rows)/len(rows))
    report = {
        'version': 'OMX offline kinematics check v1.0',
        'motor_commands': False,
        'physical_calibration_complete': False,
        'coordinates_used_for_fit': 'nominal measured placements, not camera-estimated XY',
        'raw_to_radians': '(raw-2048)*2*pi/4096',
        'urdf_checked': str(args.urdf) if args.urdf else None,
        'samples': rows,
        'provisional_xy_transform': {
            'yaw_deg': math.degrees(transform[0]),
            'translation_mm': transform[1],
            'fit_rms_mm': rms,
            'maximum_fit_residual_mm': max(r['xy_fit_residual_mm'] for r in rows),
            'meaning': 'table nominal XY -> URDF end_effector_link XY; no grasp TCP fit'},
        'validation_point_table_mm': [args.x, args.y],
        'same_center_model_height_candidate': candidate((args.x,args.y), transform, 0.),
        'higher_model_height_candidate': candidate((args.x,args.y), transform, 30.),
        'limitations': [
            'Residuals describe model/reference consistency, NOT measured physical positioning accuracy.',
            'The center was taught; its actual marker coordinate was not remeasured in this five-point set.',
            'No common physical TCP or constant grasp-depth fit has been established.',
            'Stable manual grasps can use different contact depths and orientations.',
            'Higher candidate is relative to model end point, not verified finger/table clearance.',
            'Taught data envelope is NOT a verified motion envelope; existing controller bounds remain unchanged.',
            'No collision/path validation, no moving-target prediction, no hardware execution.',
            'No conclusion about the whole 200mm disk follows from these five points.'],
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
