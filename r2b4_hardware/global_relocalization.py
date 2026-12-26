"""Finite native AMCL search; SLAM Toolbox retains localization authority.

The saved raster is read-only. No TF or velocity is published by the search.
Only a fresh, stable scan-matched candidate seeds SLAM; its new posterior must
agree before any pose is returned to L3. All work lives in the ROS edge.
"""
from collections import OrderedDict
import json
import math
import os
from pathlib import Path
import subprocess
import time


def angle_distance(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def scan_alignment(grid, scan, pose):
    """The existing diagnostic's bounded occupied-neighbour endpoint measure."""
    info = grid.info
    if abs(info.origin.orientation.x)+abs(info.origin.orientation.y)+abs(info.origin.orientation.z) > 1e-6:
        return None
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    known = hits = total = 0
    for i in range(0, len(scan.ranges_m), max(1, math.ceil(len(scan.ranges_m)/96))):
        distance = scan.ranges_m[i]
        if not scan.minimum_range_m <= distance <= scan.maximum_range_m:
            continue
        angle = 2*math.pi*i/len(scan.ranges_m)
        lx, ly = distance*math.cos(angle)+scan.lidar_x_m, distance*math.sin(angle)+scan.lidar_y_m
        mx, my = x+c*lx-s*ly, y+s*lx+c*ly
        ix = math.floor((mx-info.origin.position.x)/info.resolution)
        iy = math.floor((my-info.origin.position.y)/info.resolution)
        total += 1
        if not (0 <= ix < info.width and 0 <= iy < info.height) or grid.data[iy*info.width+ix] < 0:
            continue
        known += 1
        hits += int(any(grid.data[j*info.width+k] >= 65
            for j in range(max(0, iy-1), min(info.height, iy+2))
            for k in range(max(0, ix-1), min(info.width, ix+2))))
    return dict(sampled=total, known=known, hits=hits, ratio=hits/known if known else 0.)


class CandidateGate:
    """Source-time gate, independent of ROS and never a motor permission."""
    def __init__(self, started_ns):
        self.started_ns = started_ns
        self.last_ns = self.stable_ns = None
        self.anchor = self.candidate = None
        self.samples = 0

    def observe(self, measured_ns, now_ns, pose, covariance, alignment):
        if (measured_ns < self.started_ns or not 0 <= now_ns-measured_ns <= 500_000_000
                or self.last_ns is not None and measured_ns <= self.last_ns):
            return False
        if self.last_ns is not None and measured_ns-self.last_ns > 1_500_000_000:
            self.stable_ns, self.anchor, self.samples = None, None, 0
        self.last_ns = measured_ns
        valid = (all(math.isfinite(v) for v in (*pose, *covariance))
            and all(0 <= v <= limit for v, limit in zip(covariance, (.09, .09, .09)))
            and alignment is not None and alignment['known'] >= 20 and alignment['ratio'] >= .45)
        if not valid:
            self.stable_ns, self.anchor, self.samples = None, None, 0
            return False
        if (self.anchor is None or math.dist(pose[:2], self.anchor[:2]) > .2
                or angle_distance(pose[2], self.anchor[2]) > .15):
            self.stable_ns, self.anchor, self.samples = measured_ns, pose, 0
        self.samples += 1
        if self.samples >= 3 and measured_ns-self.stable_ns >= 2_000_000_000:
            self.candidate = tuple(pose)
            return True
        return False


class NativeGlobalRelocalizer:
    def __init__(self, node, root, map_base, metadata, ros_offset_ns):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from lifecycle_msgs.srv import ChangeState
        from std_srvs.srv import Empty
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from tools.slam_toolbox import _ros_environment, _terminate_with_parent
        from functools import partial
        self.node, self.metadata, self.ros_offset_ns = node, metadata, ros_offset_ns
        self.ChangeState, self.Empty = ChangeState, Empty
        self.started_ns = time.monotonic_ns()
        self.stage, self.error = 'STARTING', None
        self.grid = self.gate = self.seed = None
        self.amcl_map_ready_ns = None
        self.seeded_ns = self.confirmed_ns = None
        self.confirmations = 0
        self.last_update_ns = 0
        self.global_future = self.update_future = None
        self.scans = OrderedDict()
        self.alignment = self.last_candidate = None
        self.mismatch_started_ns = None
        self.relocation_required = False
        root, map_base = Path(root), Path(map_base)
        prefix = root/'runtime/deps/nav2-planner'
        env = _ros_environment(root, prefix)
        parameters = {
            'r2b4_relocalization_map': {'ros__parameters': dict(
                yaml_filename=str(map_base.with_suffix('.yaml')),
                topic_name='/r2b4/relocalization/map', frame_id='R2B4_BOOT_ROBOT_MAP')},
            'r2b4_global_localizer': {'ros__parameters': dict(
                use_sim_time=False, tf_broadcast=False, first_map_only=True,
                global_frame_id='R2B4_BOOT_ROBOT_MAP', odom_frame_id='R2B4_ODOM_LOCAL',
                base_frame_id='base_link', scan_topic='/r2b4/slam/scan',
                map_topic='/r2b4/relocalization/map', min_particles=1000, max_particles=6000,
                max_beams=60, laser_model_type='likelihood_field', laser_max_range=12.,
                laser_min_range=.15, z_hit=.8, z_rand=.2, save_pose_rate=-1.,
                # Bootstrap pose is private AMCL input only, never a SLAM seed.
                # Its first scan-linked posterior acknowledges AMCL's own map
                # receipt before the global request (1.3.13 has no map guard).
                set_initial_pose=True, transform_tolerance=.2)}}
        directory = root/'runtime/slam_toolbox'
        config = directory/'global_relocalization.yaml'
        config.write_text(json.dumps(parameters))
        self.children, self.logs, self.lifecycle = [], [], []
        self.child_failure = None
        self.stop_deadline_ns = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions = [node.create_subscription(OccupancyGrid,
            '/r2b4/relocalization/map', self._map, qos),
            node.create_subscription(PoseWithCovarianceStamped,
                '/r2b4/relocalization/pose', self._pose, 1)]
        self.global_client = node.create_client(Empty, '/r2b4/relocalization/global')
        self.update_client = node.create_client(Empty, '/r2b4/relocalization/update')
        try:
            for name, executable, remaps in (
                ('r2b4_relocalization_map', 'nav2_map_server/map_server', ()),
                ('r2b4_global_localizer', 'nav2_amcl/amcl', (
                    'amcl_pose:=/r2b4/relocalization/pose',
                    'particle_cloud:=/r2b4/relocalization/particles',
                    'reinitialize_global_localization:=/r2b4/relocalization/global',
                    'request_nomotion_update:=/r2b4/relocalization/update'))):
                log = (directory/(name+'.log')).open('a')
                self.logs.append(log)
                command = [str(prefix/'lib'/executable), '--ros-args', '--params-file', str(config),
                           '-r', '__node:='+name]
                for remap in remaps:
                    command.extend(('-r', remap))
                self.children.append(subprocess.Popen(command, cwd=root, env=env,
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    preexec_fn=partial(_terminate_with_parent, os.getpid())))
                self.lifecycle.append(dict(name=name, client=node.create_client(ChangeState, '/'+name+'/change_state'),
                                           transition=1, future=None, active=False))
        except BaseException:
            self.close()
            raise

    def _map(self, message):
        info = message.info
        if (message.header.frame_id != self.metadata['frame_id']
                or info.width != self.metadata['width'] or info.height != self.metadata['height']
                or abs(info.resolution-self.metadata['resolution_m']) > 1e-6):
            self.error = 'GLOBAL_MAP_ASSET_MISMATCH'
        else:
            self.grid = message

    def _pose(self, message):
        if self.stage not in {'STARTING', 'SEARCHING'} or self.grid is None:
            return
        measured = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec-self.ros_offset_ns
        source = self.scans.get(measured)
        if source is None or message.header.frame_id != self.metadata['frame_id']:
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        if abs(q.x)+abs(q.y) > .01 or abs(q.z*q.z+q.w*q.w-1) > .01:
            return
        if self.stage == 'STARTING':
            if self.started_ns <= measured <= time.monotonic_ns():
                self.amcl_map_ready_ns = measured
            return  # Bootstrap is an acknowledgement, never location evidence.
        pose = p.x, p.y, math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        covariance = [message.pose.covariance[i] for i in (0, 7, 35)]
        alignment = scan_alignment(self.grid, source, pose)
        self.last_candidate = dict(pose=pose, covariance=covariance, measurement_ns=measured, alignment=alignment)
        if self.gate.observe(measured, time.monotonic_ns(), pose, covariance, alignment):
            self.seed = self.gate.candidate
            self.stage = 'SEED_READY'

    def observe_scan(self, scan, aligned, last_pose=None):
        self.scans[scan.measurement_ns] = scan
        while len(self.scans) > 64:
            self.scans.popitem(last=False)
        if self.stage != 'READY' or self.grid is None or last_pose is None:
            return
        pose, previous_odom = last_pose
        # Project the last completed SLAM correction using only original odom.
        yaw = pose[2]-previous_odom.yaw_rad
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = aligned.x_m-previous_odom.x_m, aligned.y_m-previous_odom.y_m
        projected = (pose[0]+c*dx-s*dy, pose[1]+s*dx+c*dy, aligned.yaw_rad+yaw)
        self.alignment = scan_alignment(self.grid, scan, projected)
        bad = (self.alignment is not None and self.alignment['sampled'] >= 20
               and (self.alignment['known'] < 20 or self.alignment['ratio'] < .2))
        if not bad:
            self.mismatch_started_ns = None
        elif self.mismatch_started_ns is None:
            self.mismatch_started_ns = scan.measurement_ns
        elif scan.measurement_ns-self.mismatch_started_ns >= 2_000_000_000:
            self.relocation_required = True
            self.stage = 'RELOCATION_REQUIRED'

    def seeded(self, now_ns):
        self.seeded_ns = now_ns
        self.stage = 'VERIFYING_SLAM'

    def admit_slam(self, pose, measured_ns):
        if self.stage == 'READY':
            return True
        if self.stage != 'VERIFYING_SLAM' or measured_ns <= self.seeded_ns:
            return False
        if math.dist(pose[:2], self.seed[:2]) > .35 or angle_distance(pose[2], self.seed[2]) > .25:
            self.confirmations, self.confirmed_ns = 0, None
            return False
        self.confirmations += 1
        self.confirmed_ns = measured_ns if self.confirmed_ns is None else self.confirmed_ns
        if self.confirmations >= 3 and measured_ns-self.confirmed_ns >= 500_000_000:
            self.stage = 'READY'
            self._finish_search(time.monotonic_ns())
            return True
        return False

    def _finish_search(self, now_ns):
        """Release finite search children without waiting in the scan loop."""
        if self.stop_deadline_ns is None:
            self.stop_deadline_ns = now_ns+1_000_000_000
            for child in self.children:
                if child.poll() is None:
                    child.terminate()
        for child in self.children:
            if child.poll() is None and now_ns >= self.stop_deadline_ns:
                child.kill()
        if all(child.poll() is not None for child in self.children):
            for log in self.logs:
                log.close()

    def poll(self, now_ns):
        if self.stage in {'READY', 'RELOCATION_REQUIRED', 'FAILED'}:
            self._finish_search(now_ns)
            return
        if self.error or now_ns-self.started_ns > 90_000_000_000:
            self.error = self.error or 'GLOBAL_LOCALIZATION_TIMEOUT'
            self.stage = 'FAILED'
            self._finish_search(now_ns)
            return
        for index, child in enumerate(self.children):
            code = child.poll()
            if code is not None:
                self.child_failure = dict(name=self.lifecycle[index]['name'], pid=child.pid, returncode=code)
                self.error, self.stage = 'GLOBAL_LOCALIZATION_CHILD_EXITED', 'FAILED'
                return
        for state in self.lifecycle:
            if state['active']:
                continue
            future = state['future']
            if future is not None and future.done():
                if future.exception() or not future.result().success:
                    self.error = 'GLOBAL_LOCALIZATION_LIFECYCLE_FAILED'
                    return
                state['active'] = state['transition'] == 3
                state['transition'], state['future'] = 3, None
            if not state['active'] and state['future'] is None and state['client'].service_is_ready():
                request = self.ChangeState.Request()
                request.transition.id = state['transition']
                state['future'] = state['client'].call_async(request)
        if (not all(state['active'] for state in self.lifecycle) or self.grid is None
                or self.amcl_map_ready_ns is None):
            return
        if self.global_future is None and self.global_client.service_is_ready():
            self.global_future = self.global_client.call_async(self.Empty.Request())
        if self.stage == 'STARTING' and self.global_future is not None and self.global_future.done():
            if self.global_future.exception():
                self.error = 'GLOBAL_LOCALIZATION_REQUEST_FAILED'
                return
            self.gate = CandidateGate(now_ns)
            self.stage = 'SEARCHING'
        if self.stage == 'SEARCHING' and now_ns-self.last_update_ns >= 1_000_000_000:
            if self.update_client.service_is_ready() and (self.update_future is None or self.update_future.done()):
                self.update_future = self.update_client.call_async(self.Empty.Request())
                self.last_update_ns = now_ns

    def snapshot(self):
        return dict(enabled=True, state=self.stage, error=self.error, started_ns=self.started_ns,
                    child_failure=getattr(self, 'child_failure', None),
                    amcl_map_ready_ns=getattr(self, 'amcl_map_ready_ns', None),
                    candidate=self.last_candidate, seed=self.seed, seeded_ns=self.seeded_ns,
                    confirmations=self.confirmations, alignment=self.alignment,
                    relocation_required=self.relocation_required, motor_authority=False)

    def close(self):
        for child in self.children:
            if child.poll() is None:
                child.terminate()
        deadline = time.monotonic()+1.
        for child in self.children:
            try:
                child.wait(timeout=max(.01, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=1.)
        for log in self.logs:
            log.close()
