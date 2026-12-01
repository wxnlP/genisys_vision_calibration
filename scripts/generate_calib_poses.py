"""Offline pose generation for a serial arm with bounded revolute joints.
Center is root-to-TCP XYZ/RPY (m/deg), R = Rz(yaw) Ry(pitch) Rx(roll).
Requires Pinocchio, numpy, scipy, PyYAML. No mesh files or robot connection needed.
"""
# Relative to the configured center: XYZ in base axes (m), RPY increments (deg).
# Each region contributes ten stratified samples, rather than replaying stored poses.
REGIONS = [
    ('Central yaw sweep', (-.025,-.14,-.025,-32,-8,-50), (.025,.14,.025,20,12,50)),
    ('Forward reach', (.045,-.11,-.045,-40,-5,-38), (.095,.11,.005,22,14,38)),
    ('Lateral sweep', (-.045,-.20,-.035,-45,-12,-52), (.035,.20,.025,28,14,52)),
    ('High views', (-.07,-.13,.045,-38,-19,-42), (-.015,.13,.085,24,-6,42)),
    ('Low oblique views', (-.015,-.13,-.065,-48,4,-48), (.055,.13,-.03,28,17,48)),
]
GROUPS = [(10*i, region[0]) for i, region in enumerate(REGIONS)]

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def transform(pose):
    return pin.SE3(Rotation.from_euler("xyz", pose[3:], degrees=True).as_matrix(), np.asarray(pose[:3], dtype=float))


def last_wrist(urdf):
    joints = ET.parse(urdf).getroot().findall('joint')
    parent = {j.find('child').get('link'): j.find('parent').get('link') for j in joints}
    moving = {j.find('child').get('link') for j in joints if j.get('type') != 'fixed'}
    # Fixed flange/tool frames beyond the last wrist joint are not the offset origin.
    terminal = moving.copy()
    for link in moving:
        while link in parent:
            link = parent[link]
            terminal.discard(link)
    if len(terminal) != 1:
        raise ValueError('Expected a single terminal moving joint in the arm URDF')
    return terminal.pop()


def generate(urdf, center, tcp_offset=(0.,) * 6):
    model = pin.buildModelFromUrdf(str(urdf))
    wrist = last_wrist(urdf)
    frame = model.getFrameId(wrist, pin.FrameType.BODY)
    if frame == model.nframes or model.nq != model.nv:
        raise ValueError('Expected a valid wrist link and bounded single-axis joints')
    data = model.createData()
    lo, hi = model.lowerPositionLimit, model.upperPositionLimit
    base = transform(center)
    wrist_to_tcp = transform(tcp_offset)

    def solve(target, seed):
        def residual(q):
            pin.framesForwardKinematics(model, data, q)
            return pin.log6((data.oMf[frame] * wrist_to_tcp).actInv(target)).vector
        q = least_squares(residual, seed, bounds=(lo, hi), gtol=1e-12).x
        err = residual(q)
        if np.linalg.norm(err[:3]) < 1e-4 and np.linalg.norm(err[3:]) < 1e-3:
            return q

    rng = np.random.default_rng(42)
    for seed in [(lo + hi) / 2, *rng.uniform(lo, hi, size=(10, model.nq))]:
        q = solve(base, seed)
        if q is not None:
            break
    else:
        raise ValueError(f'No IK found for taught TCP pose via {wrist}')
    # Latin hypercube within each region: independently stratify all six axes.
    samples = []
    for _, low, high in REGIONS:
        u = np.column_stack([(rng.permutation(10) + rng.random(10)) / 10 for _ in range(6)])
        # Couple yaw to lateral displacement to sweep across the board.
        u[:, 5] = np.sort(u[:, 5])[np.argsort(np.argsort(u[:, 1]))]
        samples.extend(np.asarray(low) + u[np.argsort(u[:, 1])] * np.subtract(high, low))
    center_q = q.copy()
    for scale in (1., .85, .7, .55, .4, .3, .2):
        poses = []
        q = center_q.copy()
        for i, delta in enumerate(samples):
            target = transform(np.asarray(center) + scale * delta)
            candidate = solve(target, q)
            if candidate is None:
                candidate = solve(target, center_q)
            if candidate is None:
                label = next(label for start, label in reversed(GROUPS) if start <= i)
                print(f'scale={scale}: no IK for #{i+1} ({label})')
                break
            q = candidate
            poses.append(tuple(np.asarray(center) + scale * delta))
        else:
            return wrist, poses, scale
    raise ValueError('No complete 50-pose set found; output not written')


def main():
    if len(sys.argv) > 2:
        raise SystemExit('Usage: python -m scripts.generate_calib_poses [config.yaml]')
    path = Path(sys.argv[1]) if len(sys.argv) == 2 else Path(__file__).with_suffix('.yaml')
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(cfg, dict) or set(cfg) - {'urdf', 'center', 'tcp_offset', 'output'}:
        raise ValueError('Expected YAML mapping with urdf, center, tcp_offset, output')
    for key in ('center', 'tcp_offset'):
        pose = cfg.get(key)
        if not isinstance(pose, list) or len(pose) != 6 or not all(type(v) in (float, int) and np.isfinite(v) for v in pose):
            raise ValueError(f'{key}: supply six finite numbers [x, y, z, roll, pitch, yaw] in m/deg')
    urdf = path.parent / cfg['urdf']
    output = path.parent / cfg.get('output', 'calib_poses.py')
    offset = cfg['tcp_offset']
    wrist, poses, scale = generate(urdf, cfg['center'], offset)
    rows = []
    for i, pose in enumerate(poses):
        if i in dict(GROUPS):
            rows.append('    # ' + dict(GROUPS)[i])
        rows.append('    (' + ', '.join(f'{v:.9f}' for v in pose) + '),')
    output.write_text(f'# {urdf.name}, root -> TCP via {wrist}; wrist_to_tcp={offset}; XYZ/RPY in m/deg. Sampling scale={scale}; endpoint IK only.\nCALIB_POSES_XYZ = [\n' + '\n'.join(rows) + '\n]\n', encoding='utf-8')
    print(f'{output}: {len(poses)}/50 poses, scale={scale}, wrist={wrist}')


if __name__ == '__main__':
    main()
