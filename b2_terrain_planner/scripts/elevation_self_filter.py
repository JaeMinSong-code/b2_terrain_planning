"""URDF 전체 링크 FK와 visual 경계로 자기 점군 제거 영역을 계산한다."""

from collections import deque
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def origin_transform(origin):
    """URDF origin의 Rz(yaw) Ry(pitch) Rx(roll) 변환을 만든다."""
    transform = np.eye(4)
    if origin is not None:
        transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
        roll, pitch, yaw = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
        transform[:3, :3] = (axis_rotation([0, 0, 1], yaw)
                             @ axis_rotation([0, 1, 0], pitch)
                             @ axis_rotation([1, 0, 0], roll))
    if not np.isfinite(transform).all():
        raise ValueError('nonfinite URDF origin')
    return transform


class FootKinematics:
    """측정 관절 FL/FR/RL/RR × hip/thigh/calf로 모든 링크를 평가한다."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        indices = {f'{leg}_{part}_joint': 3 * leg_index + part_index
                   for leg_index, leg in enumerate(('FL', 'FR', 'RL', 'RR'))
                   for part_index, part in enumerate(('hip', 'thigh', 'calf'))}
        pending = list(root.findall('joint'))
        known = {'base_link'}
        measured = set()
        self.joints = []
        while pending:
            remaining = []
            for joint in pending:
                parent = joint.find('parent').get('link')
                child = joint.find('child').get('link')
                if parent not in known:
                    remaining.append(joint)
                    continue
                axis = None
                index = None
                if joint.get('type') in ('revolute', 'continuous'):
                    name = joint.get('name')
                    if name not in indices:
                        raise ValueError('unsupported measured joint: ' + name)
                    index = indices[name]
                    measured.add(name)
                    axis_element = joint.find('axis')
                    axis = np.array([1., 0., 0.])
                    if axis_element is not None:
                        axis = np.fromstring(axis_element.get('xyz'), sep=' ')
                    if (axis.shape != (3,) or not np.isfinite(axis).all()
                            or np.linalg.norm(axis) == 0):
                        raise ValueError('invalid joint axis: ' + name)
                elif joint.get('type') != 'fixed':
                    raise ValueError('unsupported joint: ' + joint.get('name'))
                if child in known:
                    raise ValueError('duplicate/cyclic URDF child: ' + child)
                self.joints.append((parent, child, origin_transform(joint.find('origin')),
                                    axis, index))
                known.add(child)
            if len(remaining) == len(pending):
                raise ValueError('disconnected/cyclic URDF joints')
            pending = remaining
        if measured != set(indices):
            raise ValueError('B2 requires twelve measured leg joints')
        if known != {link.get('name') for link in root.findall('link')}:
            raise ValueError('disconnected URDF links')

    def transforms(self, joints):
        joints = np.asarray(joints, dtype=float)
        if joints.shape != (4, 3) or not np.isfinite(joints).all():
            raise ValueError('invalid measured joints')
        angles = joints.ravel()
        transforms = {'base_link': np.eye(4)}
        for parent, child, origin, axis, index in self.joints:
            transform = transforms[parent] @ origin
            if axis is not None:
                motion = np.eye(4)
                motion[:3, :3] = axis_rotation(axis, angles[index])
                transform = transform @ motion
            transforms[child] = transform
        return transforms

    def feet(self, joints):
        transforms = self.transforms(joints)
        return np.array([transforms[leg + '_foot'][:3, 3]
                         for leg in ('FL', 'FR', 'RL', 'RR')])


@dataclass
class LinkBox:
    """링크 좌표의 경계와 base_link 변환. 판정과 RViz가 같은 형상을 쓴다."""

    name: str
    lower: np.ndarray
    upper: np.ndarray
    transform: np.ndarray

    def corners(self):
        local = np.array([[x, y, z] for x in (self.lower[0], self.upper[0])
                          for y in (self.lower[1], self.upper[1])
                          for z in (self.lower[2], self.upper[2])])
        return local @ self.transform[:3, :3].T + self.transform[:3, 3]


class RobotSelfFilter:
    """메시에서 추출한 링크 경계를 관절 자세로 옮겨 필터 영역을 만든다."""

    def __init__(self, model, geometry, link_padding, hip_padding, foot_padding,
                 box_padding_xy, box_top_padding):
        self.kinematics = FootKinematics(model)
        self.link_padding = float(link_padding)
        self.hip_padding = float(hip_padding)
        self.foot_padding = float(foot_padding)
        self.box_padding_xy = np.asarray(box_padding_xy, dtype=float)
        self.box_top_padding = float(box_top_padding)
        paddings = np.array([link_padding, hip_padding, foot_padding, box_top_padding])
        if (not np.isfinite(paddings).all() or np.any(paddings < 0)
                or self.box_padding_xy.shape != (2,)
                or not np.isfinite(self.box_padding_xy).all()
                or np.any(self.box_padding_xy < 0)):
            raise ValueError('invalid self filter padding')
        document = json.loads(Path(geometry).read_text(encoding='utf-8'))
        if (document.get('schema_version') != 1
                or document.get('urdf_sha256') != hashlib.sha256(Path(model).read_bytes()).hexdigest()):
            raise ValueError('self filter geometry does not match URDF; regenerate bounds')
        expected = {link.get('name') for link in ET.parse(model).getroot().findall('link')
                    if link.find('visual') is not None}
        if set(document['links']) != expected:
            raise ValueError('self filter geometry must cover every visual link')
        self.bounds = {}
        for name, entry in document['links'].items():
            lower = np.asarray(entry['lower'], dtype=float)
            upper = np.asarray(entry['upper'], dtype=float)
            if (lower.shape != (3,) or upper.shape != (3,)
                    or not np.isfinite([lower, upper]).all() or np.any(lower > upper)):
                raise ValueError('invalid visual bounds: ' + name)
            self.bounds[name] = (lower, upper)

    def regions(self, joints, sensor_height):
        transforms = self.kinematics.transforms(joints)
        boxes = []
        for name, (lower, upper) in self.bounds.items():
            padding = self.link_padding
            if name.endswith('_hip'):
                padding = self.hip_padding
            elif name.endswith('_foot'):
                padding = self.foot_padding
            lower = lower - padding
            upper = upper + padding
            if name == 'base_link':
                lower[:2] -= self.box_padding_xy
                upper[:2] += self.box_padding_xy
                upper[2] = max(upper[2], sensor_height + self.box_top_padding)
            boxes.append(LinkBox(name, lower, upper, transforms[name]))
        feet = np.array([transforms[leg + '_foot'][:3, 3]
                         for leg in ('FL', 'FR', 'RL', 'RR')])
        return boxes, feet


def measured_joints(message, appendage_ids):
    """관절 전용 appendage 배열을 ID로 정렬한다. jt_pos_enc의 자세 성분은 사용하지 않는다."""
    ids = list(message.appendage_ids)
    counts = list(message.appendage_joint_counts)
    values = list(message.appendage_actual_joints)
    if (len(ids) != len(counts) or len(ids) != len(set(ids))
            or any(n <= 0 for n in counts) or sum(counts) != len(values)):
        raise ValueError('invalid appendage joint layout')
    mapped = {}
    offset = 0
    for name, count in zip(ids, counts):
        mapped[name] = values[offset:offset + count]
        offset += count
    if any(name not in mapped or len(mapped[name]) != 3 for name in appendage_ids):
        raise ValueError('missing measured leg joints')
    result = np.asarray([mapped[name] for name in appendage_ids], dtype=float)
    if not np.isfinite(result).all():
        raise ValueError('nonfinite measured leg joints')
    return result


class JointHistory:
    """수신 시각 보간. 다음 관절 표본을 기다리지 않고 신선한 직전 측정을 사용한다."""

    def __init__(self):
        self.samples = deque(maxlen=200)

    def append(self, stamp, joints):
        if self.samples and stamp <= self.samples[-1][0]:
            self.samples.clear()
        self.samples.append((stamp, joints.copy()))

    def at(self, stamp, max_age):
        previous = None
        for current in self.samples:
            if current[0] == stamp:
                return current[1]
            if current[0] > stamp:
                if previous is None or stamp - previous[0] > max_age:
                    return None
                gap = current[0] - previous[0]
                if gap <= max_age:
                    ratio = (stamp - previous[0]) / gap
                    return previous[1] * (1 - ratio) + current[1] * ratio
                break
            previous = current
        if previous is not None and 0 <= stamp - previous[0] <= max_age:
            return previous[1]
        return None


def keep_external_points(points_body, boxes, feet, foot_radius):
    """링크 방향 박스와 발 구 내부·경계만 제외한다. 배 아래 빈 공간은 보존한다."""
    inside = np.zeros(len(points_body), dtype=bool)
    # 로봇 주변 점만 정밀 판정해 원거리 LiDAR 점군의 링크별 변환 비용을 줄인다.
    if boxes:
        corners = np.concatenate([box.corners() for box in boxes])
        candidates = np.flatnonzero(np.all(
            (points_body >= corners.min(axis=0) - 1e-9)
            & (points_body <= corners.max(axis=0) + 1e-9), axis=1))
        for box in boxes:
            local = ((points_body[candidates] - box.transform[:3, 3])
                     @ box.transform[:3, :3])
            selected = np.all((local >= box.lower - 1e-9)
                              & (local <= box.upper + 1e-9), axis=1)
            inside[candidates[selected]] = True
    for foot in feet:
        delta = points_body - foot
        inside |= np.einsum('ij,ij->i', delta, delta) <= foot_radius ** 2
    return ~inside
