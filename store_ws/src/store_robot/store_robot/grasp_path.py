"""M0609 상단 판매대의 진입·집기·직선 후퇴 경로를 제어기 BASE에서 검사한다."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_directory

from store_robot.handeye_math import T_to_posx, posx_to_T


def frame(transform):
    return kdl.Frame(kdl.Rotation(*transform[:3, :3].flatten()), kdl.Vector(*transform[:3, 3]))


class ModelPoseMismatch(RuntimeError):
    """같은 시점의 제어기 플랜지 위치와 모델의 관절 FK가 일치하지 않는다."""


class GraspPath:
    def __init__(self, base_z_mm):
        path = Path(get_package_share_directory('dsr_description2')) / 'urdf/m0609.urdf'
        model = ET.parse(path)
        self.chain = kdl.Chain()
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.Fixed),
                                          kdl.Frame(kdl.Vector(0., 0., base_z_mm / 1000))))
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

    def choose(self, source, joint_deg, flange, approach, grip):
        joints = np.radians(joint_deg)
        q = kdl.JntArray(6)
        for i, angle in enumerate(joints):
            q[i] = angle
        modeled = kdl.Frame()
        if self.fk.JntToCart(q, modeled) < 0:
            raise RuntimeError(f'{source} 순기구학 계산 실패')
        start = frame(flange)
        error = kdl.diff(start, modeled)
        mm, deg = error.vel.Norm() * 1000, np.degrees(error.rot.Norm())
        if mm > 3. or deg > 1.5:
            raise ModelPoseMismatch(f'{source} 플랜지와 M0609 모델 자세 불일치 · {mm:.2f} mm, {deg:.2f}°')
        approach, grip = posx_to_T(approach), posx_to_T(grip)
        axis = approach[:3, 3] - grip[:3, 3]
        length = np.linalg.norm(axis)
        if length < .001:
            raise RuntimeError(f'{source} 직선 후퇴 방향을 결정할 수 없음')
        axis /= length
        # 기존 후퇴점의 XY를 사용하고, 집은 위치에서 베이스 Z로 10 mm 올라가며 빠진다.
        distance = (flange[:3, 3] - grip[:3, 3]) @ axis
        if distance < length:
            raise RuntimeError(f'{source} 보기 위치가 접근점보다 안쪽임 · 직선 후퇴 경로 확인 필요')
        retreat = grip.copy()
        retreat[:2, 3] += axis[:2] * distance
        retreat[2, 3] += .010
        best, selected = None, None
        for angle in ((0, 90, -90, 180) if source == 'BOX4' else (0,)):
            roll = posx_to_T([0., 0., 0., angle, 0., 0.])
            poses = [p @ roll for p in (approach, grip, retreat)]
            score = self.score(joints, start, [frame(p) for p in poses])
            if score is not None and (best is None or score > best):
                best = score
                selected = tuple(T_to_posx(p) for p in poses)
        if selected is None:
            raise RuntimeError(f'{source} 진입·집기·직선 후퇴 가능한 손목 자세 없음 · 집기 보류')
        return selected
