#!/usr/bin/env python3
"""독립된 센서 시계의 수신 시각 정렬과 원본 시각 모드를 검증한다."""
from collections import deque
from contextlib import ExitStack
import copy
import json
import os
from pathlib import Path
import struct
from types import SimpleNamespace
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformException

PACKAGE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PACKAGE / 'scripts'))
sys.path.insert(0, str(PACKAGE.parents[1] / 'b2_deploy_ws/scripts/_internal'))
import elevation_input_adapter as adapter


class ElevationInputAdapterTest(unittest.TestCase):
    def test_cloud_subscription_ownership(self):
        with ExitStack() as stack:
            logs = stack.enter_context(tempfile.TemporaryDirectory())
            stack.enter_context(patch.dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=logs))
            adapter.rclpy.init(args=[], domain_id=188)
            stack.callback(adapter.rclpy.shutdown)
            for options, expected in [({}, 1), ({'subscribe_cloud': False}, 0)]:
                with self.subTest(options=options), ExitStack() as cleanup:
                    node = adapter.ElevationInputAdapter(**options)
                    cleanup.callback(node.destroy_node)
                    topics = [sub.topic_name for sub in node.subscriptions]
                    self.assertEqual(topics.count(node.cfg['cloud_topic']), expected)
                    self.assertIn(node.cfg['odom_topic'], topics)
                    self.assertIn(node.cfg['state_topic'], topics)
                    cloud = PointCloud2()
                    cloud.header.stamp = Time(sec=1)
                    cloud.header.frame_id = 'lidar'
                    with patch.object(node, 'process') as process:
                        node.on_cloud(cloud)
                    process.assert_called_once_with()
                    self.assertIs(node.clouds[-1][-1], cloud)

    def fixture(self, receive=True, stamp=231):
        cloud = PointCloud2()
        cloud.header.stamp = Time(sec=stamp)
        cloud.header.frame_id = 'lidar'
        clock = Mock()
        clock.now.return_value.nanoseconds = 100000000000
        clock.now.return_value.to_msg.return_value = Time(sec=100)
        alignment_stamp = stamp
        if receive:
            alignment_stamp = 100
        node = SimpleNamespace(
            cfg={'use_receive_time': receive, 'max_age': 1.0, 'queue_wait': .35,
                 'max_odom_gap': .3, 'body_frame': 'base_link',
                 'body_frame_alias': 'robot_center', 'extrinsic_parent': '',
                 'extrinsic_child': '', 'extrinsic_child_from_cloud': False,
                 'reset_distance': 1.0, 'reset_angle': 1.2,
                 'crop_half_extent': 0.0, 'voxel_size': 0.0},
            reset_pending=False, last_good=time.monotonic(), last_odom_stamp=None,
            clouds=deque([(time.monotonic(), Time(sec=100), cloud)], maxlen=1),
            poses=deque([
                adapter.Pose(alignment_stamp - .1, 'odom', 'base_link', np.zeros(3), np.array([0., 0., 0., 1.])),
                adapter.Pose(alignment_stamp + .1, 'odom', 'base_link', np.array([2., 0., 0.]), np.array([0., 0., 0., 1.]))]),
            get_clock=Mock(return_value=clock), status=Mock(),
            points_pub=Mock(), tf_pub=Mock(), tf_buffer=Mock(),
            lookup=Mock(return_value=(np.zeros(3), np.array([0., 0., 0., 1.]))))
        return node, cloud

    def process(self, node):
        with patch.object(adapter, 'decode_xyz', return_value=np.array([[1., 2., 3.]])):
            adapter.ElevationInputAdapter.process(node)

    def test_receive_time_aligns_local_times_and_preserves_input(self):
        node, cloud = self.fixture()
        self.process(node)
        output = node.points_pub.publish.call_args.args[0]
        transforms = node.tf_pub.publish.call_args.args[0].transforms
        self.assertEqual(cloud.header.stamp.sec, 231)
        self.assertEqual(output.header.stamp.sec, 100)
        self.assertTrue(all(t.header.stamp == output.header.stamp for t in transforms))
        self.assertAlmostEqual(transforms[0].transform.translation.x, 1.0)
        self.assertTrue(all(call.args[2] == output.header.stamp for call in node.lookup.call_args_list))
        self.assertEqual(len(node.clouds), 0)

    def test_independent_clocks_align_through_real_callbacks(self):
        node, cloud = self.fixture(stamp=242)
        node.poses.clear()
        node.clouds.clear()
        node.cloud_frame = None
        node.last_cloud_stamp = None
        node.process = lambda: self.process(node)
        clock = node.get_clock()
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        odom.header.stamp = Time(sec=109, nanosec=400000000)
        clock.now.return_value.nanoseconds = 99900000000
        adapter.ElevationInputAdapter.on_odom(node, odom)
        clock.now.return_value.nanoseconds = 100000000000
        adapter.ElevationInputAdapter.on_cloud(node, cloud)
        node.points_pub.publish.assert_not_called()
        odom.header.stamp = Time(sec=109, nanosec=600000000)
        odom.pose.pose.position.x = .2
        clock.now.return_value.nanoseconds = 100100000000
        adapter.ElevationInputAdapter.on_odom(node, odom)
        output = node.points_pub.publish.call_args.args[0]
        transforms = node.tf_pub.publish.call_args.args[0].transforms
        self.assertEqual(output.header.stamp, Time(sec=100))
        self.assertAlmostEqual(transforms[0].transform.translation.x, .1)
        self.assertTrue(all(t.header.stamp == output.header.stamp for t in transforms))
        self.assertEqual(cloud.header.stamp, Time(sec=242))
        self.assertEqual(odom.header.stamp, Time(sec=109, nanosec=600000000))
        self.assertEqual(len(node.clouds), 0)

    def test_original_odom_keeps_source_stamp(self):
        node, _ = self.fixture(receive=False, stamp=100)
        node.poses.clear()
        node.clouds.clear()
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.header.stamp = Time(sec=95)
        odom.pose.pose.orientation.w = 1.
        adapter.ElevationInputAdapter.on_odom(node, odom)
        self.assertEqual(node.poses[-1].stamp, 95.)

    def test_receive_mode_preserves_source_clock_reset(self):
        node, _ = self.fixture()
        node.poses.clear()
        node.clouds.clear()
        node.reset = Mock()
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        odom.header.stamp = Time(sec=110)
        adapter.ElevationInputAdapter.on_odom(node, odom)
        node.get_clock().now.return_value.nanoseconds = 100100000000
        adapter.ElevationInputAdapter.on_odom(node, odom)
        self.assertEqual(len(node.poses), 1)
        odom.header.stamp = Time(sec=109)
        adapter.ElevationInputAdapter.on_odom(node, odom)
        node.reset.assert_called_once_with('odometry discontinuity/frame change')

    def test_continuous_clouds_report_missing_odometry(self):
        node, cloud = self.fixture()
        node.poses.clear()
        node.last_good = time.monotonic() - 2
        for _ in range(3):
            node.clouds.append((time.monotonic(), Time(sec=100), cloud))
            self.process(node)
        node.points_pub.publish.assert_not_called()
        self.assertEqual(len(node.clouds), 1)
        node.status.assert_called_with(
            'waiting: waiting for bracketing odometry (no extrapolation)')

    def test_default_gui_cloud_without_map_server(self):
        node, _ = self.fixture()
        node.cfg['wait_for_map_reset'] = False
        node.reset_pending = True
        node.clear_future = None
        node.clear_client = Mock()
        node.clear_client.service_is_ready.return_value = False
        self.process(node)
        node.points_pub.publish.assert_called_once()
        node.tf_pub.publish.assert_called_once()
        self.assertTrue(node.reset_pending)

    def test_successful_reset_clears_service_wait_status(self):
        node, _ = self.fixture()
        node.reset_pending = True
        node.clear_future = Mock()
        node.clear_future.done.return_value = True
        node.clear_future.result.return_value.success = True
        self.process(node)
        self.assertFalse(node.reset_pending)
        node.status.assert_called_once_with(
            'waiting: pointcloud, odometry and sensor extrinsic TF')

    def test_original_time_mode_keeps_timestamp(self):
        node, cloud = self.fixture(receive=False, stamp=100)
        self.process(node)
        self.assertEqual(node.points_pub.publish.call_args.args[0].header.stamp, cloud.header.stamp)

    def test_original_time_mode_rejects_future_input(self):
        node, _ = self.fixture(receive=False)
        self.process(node)
        node.points_pub.publish.assert_not_called()
        self.assertEqual(len(node.clouds), 0)

    def test_receive_age_expires(self):
        node, cloud = self.fixture()
        node.clouds[0] = (time.monotonic() - 2, Time(sec=100), cloud)
        self.process(node)
        node.points_pub.publish.assert_not_called()
        self.assertEqual(len(node.clouds), 0)

    def test_missing_odometry_waits(self):
        node, _ = self.fixture()
        node.poses.clear()
        self.process(node)
        node.points_pub.publish.assert_not_called()
        self.assertEqual(len(node.clouds), 1)

    def test_latest_cloud_is_processed_immediately(self):
        node, cloud = self.fixture()
        node.clouds.clear()
        node.cloud_frame = None
        node.last_cloud_stamp = None
        node.process = Mock()
        adapter.ElevationInputAdapter.on_cloud(node, cloud)
        second = PointCloud2()
        second.header.frame_id = 'lidar'
        second.header.stamp = Time(sec=232)
        adapter.ElevationInputAdapter.on_cloud(node, second)
        self.assertEqual(node.process.call_count, 2)
        self.assertEqual(len(node.clouds), 1)
        self.assertIs(node.clouds[0][2], second)
        self.assertEqual(node.clouds[0][1].sec, 100)

    def test_body_alias_prefers_real_tf_and_never_aliases_sensor(self):
        node, _ = self.fixture()
        transform = TransformStamped()
        transform.transform.translation.x = .4
        transform.transform.rotation.w = 1.
        node.tf_buffer.lookup_transform.return_value = transform
        lookup = adapter.ElevationInputAdapter.lookup
        position, _ = lookup(node, 'robot_center', 'base_link', Time(sec=231))
        self.assertAlmostEqual(position[0], .4)
        node.tf_buffer.lookup_transform.side_effect = TransformException('missing')
        position, attitude = lookup(node, 'robot_center', 'base_link', Time(sec=231))
        np.testing.assert_array_equal(position, np.zeros(3))
        np.testing.assert_array_equal(attitude, [0., 0., 0., 1.])
        with self.assertRaises(TransformException):
            lookup(node, 'robot_center', 'base_link', Time(sec=231), sensor=True)



class SelfFilterTest(unittest.TestCase):
    def setUp(self):
        from elevation_self_filter import JointHistory, RobotSelfFilter
        self.model = Path(__file__).resolve().parents[2] / 'model/unitree_b2/b2.urdf'
        self.geometry = self.model.with_name('self_filter_geometry.json')
        self.robot_filter = RobotSelfFilter(
            self.model, self.geometry, .04, .08, 0., [0., .08], .05)
        self.kinematics = self.robot_filter.kinematics
        self.joints = np.tile(np.deg2rad([0., 44.30, -85.94]), (4, 1))
        self.nominal = self.kinematics.feet(self.joints)
        self.node = SimpleNamespace(
            cfg={'self_filter.joint_max_age': .15, 'crop_half_extent': 0.0},
            robot_filter=self.robot_filter, joint_history=JointHistory(),
            foot_radius=.032, filter_markers=Mock(), filter_status=Mock())
        self.node.publish_filter_markers = lambda *args: (
            adapter.ElevationInputAdapter.publish_filter_markers(self.node, *args))

    def filter(self, points, joints=None):
        if joints is None:
            joints = self.joints
        self.node.joint_history.append(100., joints)
        return adapter.ElevationInputAdapter.filter_self_points(
            self.node, points, np.zeros(3), np.array([0., 0., 0., 1.]), Time(sec=100))

    def test_urdf_nominal_and_moving_foot_fk(self):
        np.testing.assert_allclose(self.nominal[0], [.31661149, .19173, -.5120595], atol=1e-7)
        np.testing.assert_allclose(self.nominal[3], [-.34038851, -.19173, -.5120595], atol=1e-7)
        moved = self.joints.copy()
        moved[0, 0] = .5
        feet = self.kinematics.feet(moved)
        self.assertGreater(np.linalg.norm(feet[0] - self.nominal[0]), .1)
        np.testing.assert_allclose(feet[1:], self.nominal[1:])

    def test_measured_appendage_order_and_invalid_array(self):
        from elevation_self_filter import measured_joints
        ids = ['leg_fl', 'leg_fr', 'leg_rl', 'leg_rr']
        message = SimpleNamespace(appendage_ids=ids[::-1], appendage_joint_counts=[3]*4,
                                  appendage_actual_joints=list(range(12)), jt_pos_enc=[999.]*13)
        result = measured_joints(message, ids)
        np.testing.assert_array_equal(result, [[9,10,11], [6,7,8], [3,4,5], [0,1,2]])
        message.appendage_joint_counts = [3,3,3,4]
        with self.assertRaises(ValueError):
            measured_joints(message, ids)

    def test_oriented_box_boundaries_and_outside_are_distinct(self):
        from elevation_self_filter import LinkBox, axis_rotation, keep_external_points
        lower, upper = np.array([-.34,-.19,-.51]), np.array([.32,.19,.17851])
        transform = np.eye(4)
        transform[:3, :3] = axis_rotation([1., 2., 3.], .7)
        transform[:3, 3] = [.5, -.4, .2]
        box = LinkBox('test', lower, upper, transform)
        local = np.array([[0,0,0], lower, upper, lower - .001, upper + .001])
        points = local @ transform[:3, :3].T + transform[:3, 3]
        np.testing.assert_array_equal(
            keep_external_points(points, [box], np.empty((0,3)), .032),
            [False,False,False,True,True])

    def test_joint_time_alignment_and_expiration(self):
        history = self.node.joint_history
        history.append(100., self.joints)
        history.append(100.1, self.joints + .2)
        np.testing.assert_allclose(history.at(100.05, .15), self.joints + .1)
        np.testing.assert_allclose(history.at(100.12, .15), self.joints + .2)
        self.assertIsNone(history.at(99.9, .15))
        self.assertIsNone(history.at(100.3, .15))

    def test_hip_overhang_and_upper_mount_removed_belly_terrain_preserved(self):
        # x=.39는 예전 nominal 발 박스 앞면(.3166) 바깥이다.
        points = np.array([[.39,.07,0.], [-.39,-.07,0.], [0.,0.,.22],
                           [0.,.25,.2], [0.,0.,-.2], [0.,.15,-.3],
                           [0.,0.,-.51], [0.,0.,-.55], [1.,1.,0.]])
        np.testing.assert_allclose(self.filter(points), points[4:])
        boxes, _ = self.robot_filter.regions(self.joints, .17851)
        base = next(box for box in boxes if box.name == 'base_link')
        self.assertAlmostEqual(base.lower[2], -.144984, places=6)
        self.assertGreaterEqual(base.upper[2], .22851)

    def test_hierarchy_matches_all_link_and_foot_checks(self):
        from elevation_self_filter import keep_external_points
        rng = np.random.default_rng(42)
        for height in (.17851, .42):
            for _ in range(5):
                joints = self.joints + rng.uniform(-.45, .45, (4, 3))
                boxes, feet = self.robot_filter.regions(joints, height)
                points = np.vstack([rng.uniform(-.75, .75, (3000, 3)), feet,
                                    *(box.corners() for box in boxes)])
                expected = np.ones(len(points), dtype=bool)
                for box in boxes:
                    local = (points - box.transform[:3, 3]) @ box.transform[:3, :3]
                    expected &= ~np.all((local >= box.lower - 1e-9)
                                        & (local <= box.upper + 1e-9), axis=1)
                for foot in feet:
                    expected &= np.sum((points - foot)**2, axis=1) > .032**2
                actual = keep_external_points(points, boxes, feet, .032)
                np.testing.assert_array_equal(actual, expected)

    def test_foot_sphere_outside_link_bounds(self):
        from elevation_self_filter import keep_external_points
        points = np.array([[1., 0., 0.], [1.125, 0., 0.], [1.126, 0., 0.]])
        feet = np.array([[1., 0., 0.]])
        np.testing.assert_array_equal(keep_external_points(points, [], feet, .125),
                                      [False, False, True])

    def test_crop_before_self_filter_and_skip_unobserved_markers(self):
        self.node.cfg['crop_half_extent'] = 1.
        self.node.filter_markers.get_subscription_count.return_value = 0
        self.node.joint_history.append(100., self.joints)
        points = np.array([[.5, 0., 0.], [.51, 0., 0.], [-.5, 0., 0.]])
        with patch.object(adapter, 'keep_external_points',
                          wraps=adapter.keep_external_points) as check, patch.object(
                              adapter, 'Marker', side_effect=AssertionError('unused marker')):
            result = adapter.ElevationInputAdapter.filter_self_points(
                self.node, points, np.array([.5, 0., 0.]), np.array([0., 0., 0., 1.]),
                Time(sec=100))
        np.testing.assert_array_equal(check.call_args.args[0], [[1., 0., 0.], [0., 0., 0.]])
        np.testing.assert_array_equal(result, points[:1])
        self.node.filter_markers.publish.assert_not_called()
        self.node.filter_status.publish.assert_called_once()

    def test_all_visual_bounds_follow_moving_links(self):
        from elevation_self_filter import keep_external_points
        moved = self.joints + np.array([[.5,.3,-.2], [-.4,.2,.3],
                                       [.3,-.4,.2], [-.2,.3,-.3]])
        boxes, feet = self.robot_filter.regions(moved, .17851)
        self.assertEqual(len(boxes), len(self.robot_filter.bounds))
        for box in boxes:
            with self.subTest(link=box.name):
                # 다른 링크에 의존하지 않고 경계를 포함한 꼭짓점 전체를 제거한다.
                keep = keep_external_points(box.corners(), [box], np.empty((0,3)), .032)
                self.assertFalse(keep.any())
                raw_lower, raw_upper = self.robot_filter.bounds[box.name]
                self.assertTrue(np.all(box.lower <= raw_lower))
                self.assertTrue(np.all(box.upper >= raw_upper))
        self.assertFalse(keep_external_points(feet, boxes, feet, .032).any())

    def test_moving_calf_does_not_erase_its_old_location(self):
        from elevation_self_filter import keep_external_points
        old_boxes, _ = self.robot_filter.regions(self.joints, .17851)
        old = next(box for box in old_boxes if box.name == 'FL_calf')
        moved = self.joints.copy()
        moved[0, 0] = .7
        boxes, _ = self.robot_filter.regions(moved, .17851)
        calf = next(box for box in boxes if box.name == 'FL_calf')
        local = (old.lower + old.upper) / 2
        points = np.array([local @ old.transform[:3, :3].T + old.transform[:3, 3],
                           local @ calf.transform[:3, :3].T + calf.transform[:3, 3]])
        np.testing.assert_array_equal(
            keep_external_points(points, [calf], np.empty((0,3)), .032), [True, False])

    def test_sensor_rotation_filter_and_marker_geometry(self):
        from elevation_self_filter import axis_rotation
        moved = self.joints.copy()
        moved[0, 0] = .5
        feet = self.kinematics.feet(moved)
        self.node.joint_history.append(100., moved)
        sensor_p = np.array([.34218, 0, .17851])
        sensor_q = np.array([0., 0., np.sin(.3), np.cos(.3)])
        body_points = np.array([[0.,0.,0.], feet[0], [1.,1.,-.55]])
        sensor_points = (body_points - sensor_p) @ axis_rotation([0,0,1], .6)
        output = adapter.ElevationInputAdapter.filter_self_points(
            self.node, sensor_points, sensor_p, sensor_q, Time(sec=100))
        np.testing.assert_allclose(output, sensor_points[2:])
        markers = self.node.filter_markers.publish.call_args.args[0].markers
        link_markers = [m for m in markers if m.ns == 'self_filter_links']
        self.assertTrue(all(len(m.points) == 24 for m in link_markers))
        self.assertTrue(all(m.header.frame_id == 'elevation_base' for m in markers))
        self.assertTrue(all(m.header.stamp == Time(sec=100) for m in markers))
        foot_marker = next(m for m in markers if m.ns == 'self_filter_feet')
        self.assertAlmostEqual(foot_marker.scale.x, .064)
        self.assertAlmostEqual(foot_marker.pose.position.y, feet[0,1])
        boxes, _ = self.robot_filter.regions(moved, sensor_p[2])
        for box, marker in zip(boxes, link_markers):
            self.assertEqual(box.name, marker.text)
            corners = np.array([[p.x, p.y, p.z] for p in marker.points])
            np.testing.assert_allclose(corners.min(axis=0), box.corners().min(axis=0))
            np.testing.assert_allclose(corners.max(axis=0), box.corners().max(axis=0))
        self.assertIn('measured_feet=4/4', self.node.filter_status.publish.call_args.args[0].data)

    def test_stale_joints_withhold_cloud_and_clear_markers(self):
        self.node.joint_history.append(99., self.joints)
        points = np.array([[0.,0.,0.], [1.,1.,-.55]])
        with self.assertRaisesRegex(ValueError, 'fresh measured joints'):
            adapter.ElevationInputAdapter.filter_self_points(
                self.node, points, np.zeros(3), np.array([0.,0.,0.,1.]), Time(sec=100))
        markers = self.node.filter_markers.publish.call_args.args[0].markers
        self.assertEqual(len(markers), 1)
        self.assertEqual(markers[0].action, adapter.Marker.DELETEALL)
        self.assertIn('measured_feet=0/4', self.node.filter_status.publish.call_args.args[0].data)

    def test_stale_joint_scan_expires_without_map_publication_and_recovers(self):
        helper = ElevationInputAdapterTest()
        node, cloud = helper.fixture()
        node.cfg['self_filter.enabled'] = True
        node.clouds[0] = (time.monotonic() - .5, Time(sec=100), cloud)
        node.filter_self_points = lambda *args: (
            adapter.ElevationInputAdapter.filter_self_points(self.node, *args))
        helper.process(node)
        self.assertFalse(node.clouds)
        node.points_pub.publish.assert_not_called()
        node.status.assert_called_with('dropped: self filter requires fresh measured joints')
        self.node.joint_history.append(100., self.joints)
        node.clouds.append((time.monotonic(), Time(sec=100), cloud))
        helper.process(node)
        node.points_pub.publish.assert_called_once()

    def test_mismatched_geometry_and_invalid_padding_rejected(self):
        from elevation_self_filter import RobotSelfFilter
        document = json.loads(self.geometry.read_text())
        wrong_hash = copy.deepcopy(document)
        wrong_hash['urdf_sha256'] = 'wrong'
        missing_link = copy.deepcopy(document)
        del missing_link['links']['FL_hip']
        invalid_bounds = copy.deepcopy(document)
        invalid_bounds['links']['FL_hip']['lower'] = [float('nan'), 0., 0.]
        with tempfile.TemporaryDirectory() as directory:
            geometry = Path(directory) / 'bounds.json'
            for invalid in (wrong_hash, missing_link, invalid_bounds):
                geometry.write_text(json.dumps(invalid))
                with self.assertRaises(ValueError):
                    RobotSelfFilter(self.model, geometry, .04, .08, 0., [0., .08], .05)
        for padding in (-.01, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                RobotSelfFilter(self.model, self.geometry, padding, .08, 0., [0., .08], .05)

    def test_visual_extraction_applies_scale_origin_and_stl_formats(self):
        from generate_self_filter_geometry import generate_geometry, mesh_vertices
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            mesh = directory / 'shape.obj'
            mesh.write_text('v 0 0 0\nv 1 0 0\nv 0 1 1\n')
            urdf = directory / 'test.urdf'
            urdf.write_text('''<robot name="test"><link name="base_link"><visual>
                <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
                <geometry><mesh filename="/meshes/shape.obj" scale="2 3 4"/></geometry>
                </visual></link></robot>''')
            document = generate_geometry(urdf, directory, 'test-revision')
            np.testing.assert_allclose(document['links']['base_link']['lower'], [-2.,2.,3.])
            np.testing.assert_allclose(document['links']['base_link']['upper'], [1.,4.,7.])
            self.assertEqual(len(document['mesh_sha256']['shape.obj']), 64)
            binary = directory / 'binary.stl'
            binary.write_bytes(b' ' * 80 + struct.pack('<I', 1)
                               + struct.pack('<12fH', 0,0,1, 0,0,0, 1,0,0, 0,1,1, 0))
            ascii_mesh = directory / 'ascii.stl'
            ascii_mesh.write_text('solid t\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 1\nendsolid t\n')
            np.testing.assert_array_equal(mesh_vertices(binary), mesh_vertices(mesh))
            np.testing.assert_array_equal(mesh_vertices(ascii_mesh), mesh_vertices(mesh))

    def test_yaml_padding_reaches_generated_real_configuration(self):
        from generate_config import load_configs
        path = self.model.parents[2] / 'config/b2_terrain.yaml'
        configs = load_configs(path)
        real = configs['elevation_input_real.yaml']['elevation_input_adapter']['ros__parameters']
        self.assertEqual(real['self_filter.link_padding'], .04)
        self.assertEqual(real['self_filter.hip_padding'], .08)
        self.assertEqual(real['self_filter.foot_padding'], 0.)

    def test_entire_cloud_removed_does_not_publish_empty_map_input(self):
        helper = ElevationInputAdapterTest()
        node, _ = helper.fixture()
        node.cfg['self_filter.enabled'] = True
        node.filter_self_points = Mock(return_value=np.empty((0,3)))
        helper.process(node)
        self.assertEqual(len(node.clouds), 0)
        node.points_pub.publish.assert_not_called()
        node.status.assert_called_with('ready: self filter removed all points in cloud')


    def test_reduction_crops_in_body_frame_and_averages_each_voxel(self):
        from elevation_common import reduce_points
        # 센서는 몸통에서 x로 1 m 앞, z축 90도 회전: 센서 +x가 몸통 +y다.
        sensor_p = np.array([1., 0., 0.])
        sensor_q = np.array([0., 0., np.sqrt(.5), np.sqrt(.5)])
        points = np.array([
            [.01, .01, .01], [.03, .03, .03],   # 같은 5 cm voxel → 평균 한 점
            [.07, .01, .01],                    # 옆 voxel
            [2.5, 0., 0.],                      # 몸통 y=2.5 → 반폭 2 m 밖
            [0., -1.5, 0.],                     # 몸통 x=2.5 → 반폭 2 m 밖
            [0., 2.5, 0.]])                     # 몸통 x=-1.5 → 안쪽
        cropped = reduce_points(points, sensor_p, sensor_q, 2., 0.)
        np.testing.assert_allclose(cropped, points[[0, 1, 2, 5]], atol=1e-6)
        reduced = reduce_points(points, sensor_p, sensor_q, 2., .05)
        self.assertEqual(reduced.dtype, np.dtype('<f4'))
        expected = np.array([[.02, .02, .02], [.07, .01, .01], [0., 2.5, 0.]])
        order = np.lexsort(reduced.T[::-1])
        np.testing.assert_allclose(reduced[order], expected[np.lexsort(expected.T[::-1])],
                                   atol=1e-6)
        # 둘 다 0이면 입력을 그대로 둔다. 음수·비유한 값은 거부한다.
        np.testing.assert_allclose(reduce_points(points, sensor_p, sensor_q, 0., 0.), points,
                                   atol=1e-6)
        for half_extent, voxel in ((-1., 0.), (0., -1.), (np.nan, 0.), (0., np.inf)):
            with self.assertRaises(ValueError):
                reduce_points(points, sensor_p, sensor_q, half_extent, voxel)

    def test_reduced_cloud_is_published_and_fully_cropped_cloud_is_not(self):
        helper = ElevationInputAdapterTest()
        node, _ = helper.fixture()
        node.cfg.update({'crop_half_extent': 4., 'voxel_size': .05})
        cloud = np.array([[1., 2., 3.], [1.01, 2.01, 3.01], [9., 0., 0.]])
        with patch.object(adapter, 'decode_xyz', return_value=cloud):
            adapter.ElevationInputAdapter.process(node)
        output = node.points_pub.publish.call_args.args[0]
        self.assertEqual((output.width, output.row_step, len(output.data)), (1, 12, 12))
        np.testing.assert_allclose(np.frombuffer(output.data, '<f4'), [1.005, 2.005, 3.005],
                                   atol=1e-5)
        node, _ = helper.fixture()
        node.cfg['crop_half_extent'] = .5
        helper.process(node)
        self.assertEqual(len(node.clouds), 0)
        node.points_pub.publish.assert_not_called()
        node.status.assert_called_with('ready: crop removed all points in cloud')

    def test_real_input_reduction_reaches_generated_configuration_only(self):
        from generate_config import load_configs
        configs = load_configs(self.model.parents[2] / 'config/b2_terrain.yaml')
        real = configs['elevation_input_real.yaml']['elevation_input_adapter']['ros__parameters']
        self.assertEqual((real['crop_half_extent'], real['voxel_size']), (3., .05))
        for name in ('elevation_input_sim.yaml', 'elevation_input_wbc.yaml'):
            parameters = configs[name]['elevation_input_adapter']['ros__parameters']
            self.assertNotIn('crop_half_extent', parameters)
            self.assertNotIn('voxel_size', parameters)


if __name__ == '__main__':
    unittest.main()
