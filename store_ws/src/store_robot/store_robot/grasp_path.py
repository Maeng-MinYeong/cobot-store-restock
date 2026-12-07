"""M0609의 현재 관절 자세에서 BOX4 손잡이까지 직선 보간한 경로를 검사한다."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_directory

from store_robot.handeye_math import T_to_posx, posx_to_T


def frame(transform):
    return kdl.Frame(kdl.Rotation(*transform[:3, :3].flatten()), kdl.Vector(*transform[:3, 3]))


class GraspPath:
    def __init__(self):
        path = Path(get_package_share_directory('dsr_description2')) / 'urdf/m0609.urdf'
        model = ET.parse(path)
        self.chain = kdl.Chain()
        limits = []
        for i in range(1, 7):
            joint = model.find(f".//joint[@name='joint_{i}']")
            origin = joint.find('origin')
            xyz = np.fromstring(origin.get('xyz'), sep=' ')
            rpy = np.fromstring(origin.get('rpy'), sep=' ')
            mount = kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))
            axis = kdl.Vector(*np.fromstring(joint.find('axis').get('xyz'), sep=' '))
            rotation = kdl.Joint(mount.p, mount.M * axis, kdl.Joint.RotAxis)
            self.chain.addSegment(kdl.Segment(rotation, mount))
            limits.append([float(joint.find('limit').get(key)) for key in ('lower', 'upper')])
        self.lower, self.upper = np.array(limits).T
        self.ik = kdl.ChainIkSolverPos_LMA(self.chain, np.ones(6), 1e-5, 100)
        self.fk = kdl.ChainFkSolverPos_recursive(self.chain)

    def score(self, joints, start, targets):
        # 직선 이동 한 구간을 10 mm / 5° 이하로 나누고 항상 직전 관절해에서 시작한다.
        q = kdl.JntArray(6)
        for i, angle in enumerate(joints):
            q[i] = angle
        travel, clearance = 0., float('inf')
        for target in targets:
            delta = kdl.diff(start, target)
            steps = max(1, int(np.ceil(max(delta.vel.Norm() / .010, delta.rot.Norm() / np.radians(5)))))
            for i in range(1, steps + 1):
                point = kdl.addDelta(start, delta, i / steps)
                solution = kdl.JntArray(6)
                if self.ik.CartToJnt(q, point, solution) < 0:
                    return None
                angles = np.array(list(solution))
                step = np.max(np.abs(angles - list(q)))
                # M0609 팔꿈치와 손목이 펴지는 위치 및 관절 제한까지의 여유.
                margin = min(np.min(angles - self.lower), np.min(self.upper - angles),
                             *(abs((angles[j] + np.pi/2) % np.pi - np.pi/2) for j in (2, 4)))
                if not np.isfinite(angles).all() or margin < np.radians(5) or step > np.radians(20):
                    return None
                clearance = min(clearance, margin)
                travel += step
                q = solution
            start = target
        return round(np.degrees(clearance)), -travel

    def choose(self, joint_deg, flange, approach, grip):
        joints = np.radians(joint_deg)
        q = kdl.JntArray(6)
        for i, angle in enumerate(joints):
            q[i] = angle
        modeled = kdl.Frame()
        self.fk.JntToCart(q, modeled)
        start = frame(flange)
        error = kdl.diff(start, modeled)
        if error.vel.Norm() > .003 or error.rot.Norm() > np.radians(1.5):
            raise RuntimeError('BOX4 경로 검사 · 현재 플랜지와 M0609 모델 자세 불일치')
        best, selected = None, None
        for angle in (0, 90, -90, 180):
            roll = posx_to_T([0., 0., 0., angle, 0., 0.])
            poses = [posx_to_T(p) @ roll for p in (approach, grip)]
            score = self.score(joints, start, [frame(p) for p in poses])
            if score is not None and (best is None or score > best):
                best = score
                selected = tuple(T_to_posx(p) for p in poses)
        if selected is None:
            raise RuntimeError('BOX4 직선 접근 가능한 손목 자세 없음 · 집기 보류')
        return selected
