"""A virtual device edge around the unchanged production execution boundary.

ROS/map/controller computation stays in the existing isolated dependency
processes. Only scan-bound compact localization and navigation enter V3.
"""
from __future__ import annotations

from collections import Counter, deque
from dataclasses import replace
from functools import partial
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace

from r2b4_orchestration.motion_simulation import DifferentialDriveExperiment
from .scenario import World, validate
from .evidence import digest, write, source_snapshot


class VirtualMotorSink:
    """Bounded passive L12 sink, with no physical device capability."""
    def __init__(self):
        self.last = None
        self.write_count = 0

    def write(self, command):
        if command.wheel_servo is not None:
            raise ValueError('duty simulation requires the duty actuator variant')
        self.last = command
        self.write_count += 1


class SyntheticVision:
    """Ideal camera measurements served through the production PERSON wire."""
    def __init__(self):
        self.generation = f"simvision{time.monotonic_ns()}"
        self.latest = None
        self.consumers = set()
        self.maximum_age_ns = 350_000_000

    def status(self):
        return {"camera_state": "ON", "running": True, "owner_generation": self.generation,
                "consumers": len(self.consumers)}

    def acquire(self, *, person=False):
        token = object()
        self.consumers.add(token)
        return token

    def release(self, token):
        self.consumers.discard(token)

    def control_state(self, generation):
        if generation != self.generation:
            raise ValueError("synthetic vision generation changed")
        return dict(owner_generation=self.generation, detection=self.latest,
            detection_status=dict(running=True, last_error=None))


class Stack:
    def __init__(self, root, output, resolved, domain, overlay, *, restore_map=None,
                 initial_pose=None, slam_mode="mapping"):
        if type(domain) is not int or not 0 <= domain <= 232 or domain == 74:
            raise ValueError("simulation requires an isolated ROS domain other than live domain 74")
        self.root, self.output, self.resolved, self.domain = root, output, resolved, domain
        self.children, self.logs, self.paused = {}, [], set()
        self.expected_exits = set()
        self.extra_pids = []
        self.lock = None
        from tools.nav2_planner import _paths, _write_geometry, _commands, _navigation_environment, _person_config
        from tools.slam_toolbox import _paths as slam_paths, _ros_environment
        paths = _paths(root)
        paths.update(work=output, socket=output/"nav.sock", status=output/"nav_status.json",
                     geometry=output/"geometry.yaml", params=output/"nav2.yaml")
        if len(str(paths["socket"]).encode()) > 100 or len(str(output/"slam.sock").encode()) > 100:
            raise ValueError("output path exceeds Unix socket length")
        self.paths = paths
        control = resolved.runtime.composition.live_control.control
        radius = _write_geometry(paths, control)
        for name, source in (("nav2", root/"conf/nav2_planner.yaml"), ("slam", root/"conf/slam_toolbox.yaml")):
            document = read_parameters(root,source)
            document = parameter_overlay(document, overlay.get(name, {}))
            rendered = subprocess.run([str(paths["prefix"]/"bin/python"),"-c",
                "import yaml,json,sys; print(yaml.safe_dump(json.load(sys.stdin),sort_keys=False))"],
                input=json.dumps(document,allow_nan=False),capture_output=True,text=True,timeout=5,check=True)
            (output/(name+".yaml")).write_text(rendered.stdout)
        nav_env = _navigation_environment(paths, root)
        slam = slam_paths(root)
        slam_env = _ros_environment(root, slam["prefix"])
        for env in (nav_env, slam_env):
            env.update(ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(output/"ros_logs"))
        geometry = {"body_bounds_m": resolved.lidar.safety_body_bounds_m,
                    "padding_m": max(control.navigation.footprint_safety_margin_m, control.lidar_safety.minimum_clearance_m),
                    "lidar_xy_m": [resolved.lidar.matcher.lidar_x_offset_m, resolved.lidar.matcher.lidar_y_offset_m]}
        limits = control.operational_constraints
        commands = _commands(paths, full=True, radius=radius, robot_geometry=geometry,
            controller_limits=(limits.max_v_mps, -min(.20, limits.max_v_mps), limits.max_omega_rad_s))
        following_paths = {**paths, "socket": output/"follow.sock", "status": output/"follow_status.json"}
        following_commands = _commands(following_paths, full=True, radius=radius, robot_geometry=geometry,
            controller_limits=(limits.max_v_mps, -min(.20, limits.max_v_mps), limits.max_omega_rad_s),
            service="following", person_config=_person_config(resolved))
        self.vision_owner = SyntheticVision()
        from r2b4_perception.vision_media_socket import VisionMediaServer
        self.vision_server = VisionMediaServer(self.vision_owner, output/"vision.sock")
        for name, command in following_commands:
            if name == "bridge":
                command += ["--vision-socket", str(output/"vision.sock")]
        commands += [("following_"+name if name in {"bridge", "lifecycle_manager"} else name, cmd)
                     for name, cmd in following_commands]
        self.commands = {name: (cmd, nav_env) for name, cmd in commands}
        self.commands.update(slam=([str(slam["prefix"]/"lib/slam_toolbox/async_slam_toolbox_node"),
                                   "--ros-args", "--params-file", str(output/"slam.yaml")], slam_env),
            slam_bridge=([str(slam["prefix"]/"bin/python"), "-m", "v3.slam_toolbox_bridge",
                          "--socket", str(output/"slam.sock"), "--status-path", str(output/"slam_status.json"),
                          "--output-dir", str(output), "--maximum-pose-age-ns", str(resolved.lidar.global_pose_max_age_ns)], slam_env))
        if restore_map is not None:
            from tools.slam_toolbox import read_map
            metadata = read_map(Path(restore_map))
            if (initial_pose is None or len(initial_pose) != 3
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in initial_pose)
                    or slam_mode not in {"localization", "mapping"}):
                raise ValueError("restoring a simulation map requires mode and three finite pose hints")
            command = self.commands["slam"][0]
            if slam_mode == "localization":
                command[0] = str(slam["prefix"]/"lib/slam_toolbox/localization_slam_toolbox_node")
            command.extend(["-p", "mode:="+slam_mode])
            self.commands["slam_bridge"][0].extend(["--restore-map", str(restore_map),
                "--map-id", metadata["map_id"], "--slam-mode", slam_mode,
                "--initial-pose", *map(str, initial_pose)])

    def save_map(self):
        """After virtual STOP, serialize the owned ROS map before shutdown."""
        from tools.slam_toolbox import finish_map_save
        status = json.loads((self.output/"slam_status.json").read_text())
        command, env = self.commands["slam_bridge"]
        target = self.output/"slam_map"
        subprocess.run([command[0], "-m", "tools.slam_toolbox", "__save", "--output", str(target)],
            cwd=self.root, env=env, capture_output=True, text=True, timeout=45, check=True)
        return finish_map_save(target, status["map_id"])

    def start(self):
        from tools.slam_toolbox import _terminate_with_parent
        self.lock = (self.root/"tmp"/f"navigation_sim_domain_{self.domain}.lock").open("a")
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self.lock.close()
            self.lock = None
            raise RuntimeError("simulation ROS domain is already in use") from exc
        self.vision_server.start()
        for name, (command, env) in self.commands.items():
            if not Path(command[0]).is_file():
                raise RuntimeError("missing simulation dependency: " + command[0])
            log = (self.output/(name+".log")).open("w")
            self.logs.append(log)
            child = subprocess.Popen(command, cwd=self.root, env=env, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                     preexec_fn=partial(_terminate_with_parent,os.getpid()))
            self.children[name] = child
            os.setpriority(os.PRIO_PROCESS, child.pid, 10)

    def check(self, memory_limit_mb=1536):
        rss_kb = cpu_ticks = 0
        pids=[os.getpid(),*self.extra_pids]
        for name, child in self.children.items():
            if child.poll() is not None:
                if name not in self.expected_exits:
                    raise RuntimeError(f"SIMULATION_PROCESS_EXIT:{name}:{child.returncode}")
                continue
            pids.append(child.pid)
        frontier=read_status(self.output/"nav_status.json").get("frontier_pid")
        if type(frontier) is int and frontier>1:
            try:
                if os.getpgid(frontier)==self.children["bridge"].pid:
                    pids.append(frontier)
            except ProcessLookupError:
                pass
        for pid in set(pids):
            try:
                # Only owned children; include their ROS executor threads in CPU.
                rss_kb += int(Path(f"/proc/{pid}/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") // 1024
                stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()
                cpu_ticks += int(stat[11]) + int(stat[12])
            except FileNotFoundError:
                pass
        if rss_kb > memory_limit_mb * 1024:
            raise RuntimeError("SIMULATION_MEMORY_BUDGET_EXCEEDED")
        return {"owned_rss_mb": rss_kb/1024, "owned_cpu_s": cpu_ticks/os.sysconf("SC_CLK_TCK")}

    def ready(self):
        from r2b4_navigation.service_readiness import probe_service
        nav = read_status(self.output/"nav_status.json")
        slam = read_status(self.output/"slam_status.json")
        now=time.monotonic_ns()
        window=nav.get("nav2_observation",{}).get("global_costmap_window")
        free_start=False
        if isinstance(window,dict) and window.get("robot_in_bounds"):
            pose=window["robot_pose_in_frame"]
            x=math.floor((pose[0]-window["origin_x_m"])/window["resolution_m"])
            y=math.floor((pose[1]-window["origin_y_m"])/window["resolution_m"])
            if 0<=x<window["width"] and 0<=y<window["height"]:
                free_start=0<=window["cells"][y*window["width"]+x]<99
        fresh=all(type(nav.get(key)) is int and 0<=now-nav[key]<=250_000_000
                  for key in ("scan_measurement_ns","odom_measurement_ns","tf_measurement_ns"))
        return (probe_service(self.output/"nav.sock", pid=self.children["bridge"].pid,
                    service="navigation")["ready"]
                and probe_service(self.output/"follow.sock", pid=self.children["following_bridge"].pid,
                    service="following")["ready"] and fresh and free_start
                and slam.get("state") == "ACTIVE" and slam.get("poses_returned", 0) > 0)

    def fault(self, fault, active):
        kind, target = fault["kind"], fault.get("target")
        if kind == "cpu_load":
            if active:
                log = (self.output/"cpu_load.log").open("a")
                self.logs.append(log)
                name = "cpu_load_" + str(len(self.children))
                command = [sys.executable, "-c", "import time; end=time.monotonic()+float(__import__('sys').argv[1]);\nwhile time.monotonic()<end: sum(i*i for i in range(10000))", str(fault["duration_s"])]
                self.children[name] = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
                self.expected_exits.add(name)
            return
        if target is None:
            return
        child = self.children[target]
        if kind == "process_pause":
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGSTOP if active else signal.SIGCONT)
                (self.paused.add if active else self.paused.discard)(target)
        elif kind == "process_exit" and active:
            self.expected_exits.add(target)
            if target in {"following_server", "following_bridge", "following_lifecycle_manager"}:
                # The native manager/bridge may close when their server dies.
                # This injected failure belongs to the Following group; RC's
                # navigation processes must still remain alive and progress.
                self.expected_exits.update({"following_server", "following_bridge", "following_lifecycle_manager"})
            os.killpg(child.pid, signal.SIGTERM)

    def close(self):
        self.vision_server.stop()
        # Resume stopped children before terminating; stop every owned process
        # group including explore_lite descendants, even if its leader exited.
        for name, child in reversed(list(self.children.items())):
            for sig in (signal.SIGCONT, signal.SIGTERM):
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 3
        error = None
        for child in reversed(list(self.children.values())):
            try:
                child.wait(timeout=max(.01, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired as exc:
                # One child stuck in kernel I/O must not skip termination of
                # the remaining groups or prevent capture finalization.
                error = error or exc
        for log in self.logs:
            log.close()
        if self.lock:
            self.lock.close()
        if error is not None:
            raise error


def read_status(path):
    try:
        return json.loads(path.read_bytes())
    except (FileNotFoundError, ValueError):
        return {}


def read_parameters(root,path):
    """YAML stays in the installed ROS environment; no control-Python dependency."""
    result = subprocess.run([str(root/"runtime/deps/nav2-planner/bin/python"),"-c",
        "import yaml,json,sys; print(json.dumps(yaml.safe_load(open(sys.argv[1]))))",str(path)],
        capture_output=True,text=True,timeout=5,check=True)
    return json.loads(result.stdout)


def _distribution(values):
    ordered = sorted(values)
    if not ordered:
        return None
    return {key: ordered[max(0, math.ceil(q*len(ordered))-1)]
        for key, q in (('p50', .5), ('p95', .95), ('p99', .99), ('max', 1.))}


def parameter_overlay(document, patch, path=""):
    """Allow numeric algorithm tuning only, never topics, plugins or geometry."""
    if not isinstance(patch, dict):
        raise ValueError("parameter overlay must be an object")
    forbidden = ("footprint", "robot_radius", "padding", "use_sim_time", "frequency", "timeout", "age", "frame", "topic", "plugin")
    result = dict(document)
    for key, value in patch.items():
        if key not in document:
            raise ValueError("unknown ROS parameter: " + path + key)
        if isinstance(value, dict) and isinstance(document[key], dict):
            result[key] = parameter_overlay(document[key], value, path+key+".")
        elif (type(value) in {int,float} and math.isfinite(value) and type(document[key]) in {int,float}
              and not any(token in key for token in forbidden)):
            result[key] = value
        else:
            raise ValueError("overlay must tune existing numeric algorithm parameters: " + path + key)
    return result


class Plant(DifferentialDriveExperiment):
    def __init__(self, *args, world, resolved, sender, receiver, local_source=None, vision_owner=None, capture_hz=5, **kwargs):
        from v3.lidar_relative_odometry import RelativeLidarOdometry
        from v3.capture_rate import validate_capture_hz
        self._capture_divisor = 50 // validate_capture_hz(capture_hz)
        self._capture_force = False
        self.world, self.resolved, self.sender, self.receiver = world, resolved, sender, receiver
        self.local_source = local_source
        self.vision_owner = vision_owner
        self._next_camera_ns = 0
        self._camera_sequence = 0
        self.pending_local_odometry = deque(maxlen=32)
        self.local_odometry_sequence = None
        self.relative_odometry = RelativeLidarOdometry(resolved.lidar.matcher)
        self.encoder_edges = {side: dict(pulse=0, timestamp=None, direction=0,
            confirmed=0) for side in ("left", "right")}
        self.faults, self.delayed = set(), deque(maxlen=24)
        self.delay_s = 0.
        self.latest_lidar = ()
        self.rolling_lidar = None
        self.pending_geometry = None
        self.latest_geometry = ()
        self.environment_started_ns = None
        self.person_samples = ()
        super().__init__(*args, **kwargs)
        if self.scenario.get('lidar_scan_duration_s', 0.):
            from .rolling_lidar import RollingLidar
            self.rolling_lidar = RollingLidar(round(self.scenario['lidar_scan_duration_s']*1e9), self.now_ns)
        if hasattr(self.writer, 'prime'):
            self.writer.prime(self.now_ns)

    def _advance(self):
        if not hasattr(self.writer, 'applied_output'):
            super()._advance()
            if self.rolling_lidar:
                self.rolling_lidar.remember_truth(self.now_ns, self.x, self.y, self.yaw)
            return
        period = self.dt_ns
        previous_v, previous_acceleration, maximum_jerk = self.previous_v, self.previous_acceleration, self.max_jerk
        try:
            self.dt_ns = self.writer.timing.servo_period_us*1000
            if period % self.dt_ns:
                raise ValueError('virtual servo period must divide the control period')
            for _ in range(period//self.dt_ns):
                self.output = self.writer.applied_output
                super()._advance()
                if self.rolling_lidar:
                    self.rolling_lidar.remember_truth(self.now_ns, self.x, self.y, self.yaw)
                self.writer.advance(self.now_ns,(self.left_distance,self.right_distance))
        finally:
            self.dt_ns = period
        # Report acceleration/jerk at the existing control cadence, regardless
        # of the firmware/plant integration substeps.
        acceleration = (self.previous_v-previous_v)/(period/1e9)
        self.max_jerk = max(maximum_jerk,abs(acceleration-previous_acceleration)/(period/1e9))
        self.previous_acceleration = acceleration

    def step(self, active=False):
        if active and self.environment_started_ns is None:
            self.environment_started_ns = self.now_ns+(self.dt_ns if self.tick else 0)
        # The plant may advance physical truth and collect inputs below, but no
        # core decision occurs before this exact pre-decision state is closed.
        with self._lock:
            self._replay_checkpoint_before = (self.composition.checkpoint()
                if self.tick % self._capture_divisor == 0 or self._capture_force else None)
            result = super().step(active)
        if hasattr(self.writer, 'applied_output'):
            self.output = self.writer.applied_output
        return result

    def _collision(self):
        return self.world.clearance(self.x,self.y,self.yaw,self.environment_elapsed_s()) <= 0

    def environment_elapsed_s(self):
        return 0. if self.environment_started_ns is None else max(0., (self.now_ns-self.environment_started_ns)/1e9)

    def _additional_samples(self, sample):
        """Ideal original image bearings; range comes from production ROS scans.

        The Core receives no person samples. Following owns the same PERSON
        transport and measurement-time fusion used by the physical robot.
        """
        elapsed = self.environment_elapsed_s()
        position = self.world.person_position(elapsed)
        if position is None or self.vision_owner is None:
            return ()
        if self.now_ns >= self._next_camera_ns:
            self._next_camera_ns = self.now_ns + round(1e9/self.scenario.get(
                "camera_hz", self.resolved.runtime.sensor_inputs.camera_device.fps))
            self._camera_sequence += 1
            person = self.scenario["person"]
            dx, dy = position[0]-self.x, position[1]-self.y
            distance = math.hypot(dx, dy)
            angle = math.atan2(dy, dx)
            bearing = math.atan2(math.sin(angle-self.yaw), math.cos(angle-self.yaw))
            camera = self.config.world_model
            camera_bearing = bearing-camera.person_camera_yaw_offset_rad
            camera_bearing = math.atan2(math.sin(camera_bearing), math.cos(camera_bearing))
            hidden = any(start <= elapsed < end for start, end in person["occlusion_s"])
            line_clear = self.world.ray(self.x, self.y, angle, elapsed) >= distance-person["radius_m"]-1e-6
            visible = (not hidden and line_clear
                and abs(camera_bearing) < camera.person_camera_horizontal_fov_rad/2)
            detections, projections = [], []
            if visible:
                half = math.asin(min(1., person["radius_m"]/max(person["radius_m"], distance)))
                confidence = next((score for start,end,score in person.get("confidence_s", [])
                    if start <= elapsed < end), .95)
                detections = [dict(confidence=confidence, box=dict(xmin=.3, xmax=.7, ymin=.15, ymax=.95))]
                projections = [dict(left_bearing_rad=bearing+half, right_bearing_rad=bearing-half,
                    geometry_quality="factory_nominal")]
            detector = self.resolved.runtime.sensor_inputs.person_detection_backend
            candidates = [(d,p) for d,p in zip(detections, projections)
                if d["confidence"] >= detector.tracking_score_threshold]
            qualified = [(d,p) for d,p in candidates if d["confidence"] >= detector.score_threshold]
            self.vision_owner.latest = dict(owner_generation=self.vision_owner.generation,
                sequence=self._camera_sequence, source_frame_sequence=self._camera_sequence,
                measurement_monotonic_ns=self.now_ns, completed_monotonic_ns=self.now_ns,
                detections=[d for d,p in qualified], projections=[p for d,p in qualified],
                tracking_candidates=[d for d,p in candidates], tracking_projections=[p for d,p in candidates],
                geometry_state="VALID")
        return ()

    def _ray_ranges(self):
        cfg = self.resolved.lidar.matcher
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x = self.x + c*cfg.lidar_x_offset_m-s*cfg.lidar_y_offset_m
        y = self.y + s*cfg.lidar_x_offset_m+c*cfg.lidar_y_offset_m
        elapsed = self.environment_elapsed_s()
        return [(angle, self.world.ray(x,y,self.yaw+angle,elapsed))
                for angle in (i*math.tau/self.lidar_ray_count for i in range(self.lidar_ray_count))]

    def _scan(self, sample):
        if self.rolling_lidar:
            return self._rolling_scan(sample)
        from v3.adapters.live_lidar import LidarPointReading
        from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan
        from v3.contracts import DataField
        from v3.lidar_safety import directional_safety_evidence
        samples, raw = super()._scan(sample)
        cfg = self.resolved.lidar.matcher
        driver=self.resolved.lidar.driver
        raw.raw_scan=tuple(LidarPointReading(point.angle_deg,point.distance_m,
            point.quality if driver.minimum_distance_m<=point.distance_m<=driver.maximum_distance_m else 0)
            for point in raw.raw_scan)
        # This existing raycast plant is an instantaneous scan model. Its exact
        # virtual measurement times qualify safety, without claiming C1 timing
        # or inventing a rolling acquisition/deskew model.
        scan = RplidarScan(raw.raw_scan_id,self.now_ns,self.now_ns,self.now_ns,self.now_ns,
            tuple(RplidarPoint(p.angle_deg,p.distance_m,p.quality,self.now_ns,self.now_ns)
                  for p in raw.raw_scan),time_source='MEASUREMENT_MONOTONIC',timestamp_uncertainty_ns=0)
        evidence = directional_safety_evidence(scan,self.resolved.lidar)
        raw.time_source, raw.timestamp_uncertainty_ns = scan.time_source, 0
        raw.measurement_timing_valid = True
        output = []
        for row in samples:
            if row.kind in {"lidar_relative_motion", "lidar_pose"}:
                # The modest base plant supplies truth-derived localization.
                # This experiment uses measured rays and the production matcher.
                continue
            if row.kind=="lidar_health":
                row=sample("lidar_health",age_ns=0,point_count=sum(point.quality>0 for point in raw.raw_scan))
            elif row.kind == "lidar_local_points":
                values = []
                for field in row.values:
                    offset = cfg.lidar_x_offset_m if field.key.endswith("_x_m") else cfg.lidar_y_offset_m if field.key.endswith("_y_m") else 0.
                    values.append(DataField(field.key, field.value+offset if offset else field.value))
                row = replace(row, values=tuple(values))
            elif row.kind == "lidar_safety_clearance":
                row = replace(sample("lidar_safety_clearance", age_ns=0, clearance_basis=evidence.clearance_basis,
                    **{f"{s.direction}_{key}": value for s in evidence.sectors for key,value in
                       (("clearance_m",s.clearance_m),("observation_count",s.valid_sample_count))}),
                    lidar_safety=evidence)
            output.append(row)
        motion = self.relative_odometry.process([
            dict(angle_rad=math.radians(point.angle_deg), dist=point.distance_m*1000.)
            for point in raw.raw_scan if point.quality > 0], self.now_ns)
        if motion is not None:
            output.append(sample("lidar_relative_motion", **motion))
        self.delayed.append((self.now_ns+round(self.delay_s*1e9), tuple(output), raw))
        return tuple(output), raw

    def _rolling_scan(self, sample):
        from v3.adapters.native_lidar_port import NativeRawLidarSnapshot
        from v3.lidar_safety import directional_safety_evidence
        scan = self.rolling_lidar.acquire(self.world, self.resolved.lidar,
            revision=self.tick//5+1, end_ns=self.now_ns,
            start_ns=self.environment_started_ns if self.environment_started_ns is not None else self.now_ns,
            ray_count=self.lidar_ray_count)
        evidence = directional_safety_evidence(scan, self.resolved.lidar)
        rows = (sample('lidar_health', age_ns=0, point_count=sum(p.quality > 0 for p in scan.points)),
            replace(sample('lidar_safety_clearance', age_ns=0, clearance_basis=evidence.clearance_basis,
                **{f'{s.direction}_{key}': value for s in evidence.sectors for key, value in
                    (('clearance_m', s.clearance_m), ('observation_count', s.valid_sample_count))}),
                lidar_safety=evidence, captured_monotonic_ns=scan.measurement_monotonic_ns))
        rows = tuple(replace(row, captured_monotonic_ns=scan.measurement_monotonic_ns) for row in rows)
        raw = NativeRawLidarSnapshot(scan.revision, self.now_ns/1e9,
            scan.scan_start_monotonic_ns, scan.scan_end_monotonic_ns, scan.measurement_monotonic_ns,
            'OK', scan.points, dict(source='simulation', time_source=scan.time_source,
                timestamp_uncertainty_ns=0, measurement_timing_valid=True))
        self.delayed.append((self.now_ns+round(self.delay_s*1e9), rows, raw))
        return rows, raw

    def _complete_geometry(self):
        from v3.adapters.live_lidar import _bounded_local_points
        from v3.contracts import DataField, DeviceSample
        from v3.lidar_geometry import lidar_point_xy
        self.rolling_lidar.remember_estimate(self.status)
        raw = self.pending_geometry
        if raw is None:
            return
        if self.now_ns-raw.measurement_monotonic_ns > min(
                self.resolved.lidar.maximum_input_age_ns, self.resolved.lidar.maximum_result_age_ns):
            self.rolling_lidar.withheld += 1
            self.pending_geometry = None
            self.rolling_lidar.reason = 'ODOMETRY_BRACKET_TIMEOUT'
            return
        points = self.rolling_lidar.correct(raw, self.resolved.lidar)
        if points is None:
            return
        cfg = self.resolved.lidar.matcher
        fields = dict(frame_id='ROBOT_BASE')
        local = _bounded_local_points(points, self.local_perception_config)
        fields['point_count'] = len(local)
        for i, point in enumerate(local):
            x, y = lidar_point_xy(math.radians(point.angle_deg), point.distance_m,
                cfg.lidar_x_offset_m, cfg.lidar_y_offset_m)
            fields.update({f'point_{i:03d}_x_m': x, f'point_{i:03d}_y_m': y, f'point_{i:03d}_quality': point.quality})
        def sample(kind, values):
            return DeviceSample('RPLIDAR_C1', kind, raw.raw_scan_id, raw.measurement_monotonic_ns,
                tuple(DataField(k, v) for k, v in values.items()))
        rows = [sample('lidar_local_points', fields)]
        motion = self.relative_odometry.process([dict(angle_rad=math.radians(p.angle_deg), dist=p.distance_m*1000.)
            for p in points if p.quality > 0], raw.measurement_monotonic_ns)
        if motion is not None:
            rows.append(sample('lidar_relative_motion', motion))
        self.latest_geometry = tuple(rows)
        self._publish_scan = replace(raw, raw_scan=points, summary={**raw.summary,
            'rotation_deskew': 'APPLIED', 'deskew_model': 'SE2_LOCAL_ODOMETRY',
            'geometry_reference_monotonic_ns': raw.measurement_monotonic_ns})
        self.rolling_lidar.applied += 1
        self.pending_geometry = None

    def _filter_samples(self, samples):
        from v3.adapters.process_lidar_port import _slam_matcher_result
        from v3.contracts import DataField, DeviceSample
        # Relative motion was computed from rays, not copied from plant truth.
        # Global corrections still come exclusively from SLAM Toolbox.
        rows = [row for row in samples if not row.kind.startswith("lidar_")]
        rows = [self._encoder_evidence(row) if row.kind == "wheel_velocity" else row for row in rows]
        # Ideal instantaneous IMU time is explicit in the virtual sensor model;
        # new simulation evidence must not enter the historical metadata branch.
        rows = [replace(row,values=row.values+tuple(DataField(k,v) for k,v in (
            ('sample_time_qualified',True),('sample_time_latest_ns',row.captured_monotonic_ns),
            ('read_started_monotonic_ns',row.captured_monotonic_ns),
            ('read_completed_monotonic_ns',row.captured_monotonic_ns))))
                if row.kind=='ekf_heading' else row for row in rows]
        if hasattr(self.writer, 'sample'):
            from v3.contracts import TickContext
            snapshot = self.writer.sample(TickContext(self.tick,self.now_ns))
            rows = [row for row in rows if row.kind!='wheel_velocity'] + list(snapshot.samples)
        while self.delayed and self.delayed[0][0] <= self.now_ns:
            _, latest, raw = self.delayed.popleft()
            if "lidar_drop" not in self.faults:
                self.latest_lidar = tuple(row for row in latest if row.kind != "lidar_pose")
                if self.rolling_lidar:
                    if self.pending_geometry is not None:
                        self.rolling_lidar.withheld += 1
                    self.pending_geometry = raw
                else:
                    self._publish_scan = raw
        rows.extend(self.latest_lidar)
        if self.rolling_lidar:
            self._complete_geometry()
            rows.extend(self.latest_geometry)
        rows = [row for row in rows if not ("imu_drop" in self.faults and row.kind == "ekf_heading")
                and not ("encoder_drop" in self.faults and row.kind == "wheel_velocity")]
        if self.local_source is not None:
            from v3.adapters.live_inputs import LiveDeviceSnapshot
            from v3.adapters.robot_localization import sensor_packet
            from v3.contracts import DeviceHealth, DeviceHealthState, TickContext
            context = TickContext(self.tick, self.now_ns)
            for row in rows:
                if row.kind in {"wheel_velocity", "ekf_heading"}:
                    packet = sensor_packet(LiveDeviceSnapshot(context,
                        DeviceHealth(row.device_id, DeviceHealthState.OK), (row,)))
                    if packet is not None:
                        self.local_source.send(packet)
            # The real isolated ROS estimator consumes virtual sensors. Truth
            # never supplies the estimate; original source times stay intact.
            rows.extend(self._local_odometry_samples(context))
        estimate = self.status.get("estimate") or {}
        if self.local_source is not None:
            # Instantaneous virtual scans can finish before ROS has estimated
            # their interval endpoint. Production scans arrive after acquisition
            # and deskew. Wait for the same completed local-history bracket;
            # presenting the interval early makes L3 reject it permanently.
            state_ns = estimate.get("local_state_monotonic_ns") or 0
            rows = [row for row in rows if row.kind != "lidar_relative_motion"
                    or row.captured_monotonic_ns <= state_ns]
        quality = estimate.get("localization_quality", {})
        odom = estimate.get("local_pose", {})
        for payload in self.sender.receive():
            self.receiver.accept(payload, now_ns=self.now_ns, current_generation=quality.get("generation"),
                odometry_ns=self.status.get("monotonic_ns",0),
                odometry_valid=(quality.get("local_translation") in {"GOOD", "DEGRADED"}
                    and quality.get("local_pose_continuous") is True and not quality.get("pose_discontinuity")))
        pose = self.receiver.last_pose
        matched=_slam_matcher_result(self.receiver,self.now_ns)
        if pose is not None and matched is not None:
            values = {"frame_id": "R2B4_BOOT_ROBOT_MAP", "x_m": pose.x_m,"y_m":pose.y_m,"yaw_rad":pose.yaw_rad,
                      "confidence": matched.summary["lidar_pose_confidence"],"r_scale":1.,"variance_x_m2":pose.variance_x_m2,
                      "variance_y_m2":pose.variance_y_m2,"variance_yaw_rad2":pose.variance_yaw_rad2,
                      "global_provider": "slam_toolbox", "slam_session_id": pose.session_id,
                      "slam_generation": pose.generation, "slam_bridge_generation": pose.bridge_generation}
            rows.append(DeviceSample("RPLIDAR_C1","lidar_pose",pose.source_sequence,pose.measurement_ns,
                                     tuple(DataField(k,v) for k,v in values.items())))
        return [replace(row,device_id=self.local_perception_config.device_id) if row.device_id=="RPLIDAR_C1" else row for row in rows]

    def _local_odometry_samples(self, context):
        # ROS runs in wall time while the plant advances fixed 20 ms steps.
        # After a bounded wall pause, a prediction can be ahead of this plant
        # tick. Stage it until its original estimate time, without retimestamping
        # it or extending the oldest sensor's freshness. L3 retains the previous
        # accepted estimate during gaps and still validates all sample fields.
        for sample in self.local_source.read(context).samples:
            if sample.sequence != self.local_odometry_sequence:
                if len(self.pending_local_odometry) == self.pending_local_odometry.maxlen:
                    raise RuntimeError("SIMULATION_LOCALIZATION_STAGING_OVERFLOW")
                self.pending_local_odometry.append(sample)
                self.local_odometry_sequence = sample.sequence
        ready = None
        while self.pending_local_odometry:
            sample = self.pending_local_odometry[0]
            stamp = next((v.value for v in sample.values if v.key == "estimate_monotonic_ns"), None)
            if type(stamp) is int and stamp > context.monotonic_ns:
                break
            ready = self.pending_local_odometry.popleft()
        return () if ready is None else (ready,)

    def _encoder_evidence(self, row):
        """Virtual encoder edges advance only after actual wheel travel.

        A scalar speed just below the reliable fit floor still has signed pulse
        liveness on hardware. Publishing snapshots cannot renew that evidence.
        This remains an ideal sensor model, not a GPIO/velocity-fit emulator.
        """
        from v3.contracts import DataField
        config = self.resolved.runtime.sensor_inputs.inputs
        values = dict(rejection_code="NONE")
        for side in ("left", "right"):
            step = getattr(config.encoder_backend, f"{side}_step_distance_m")
            distance, speed = getattr(self, side+"_distance"), getattr(self, side)
            pulse = math.trunc(distance/step)
            state = self.encoder_edges[side]
            delta = pulse-state["pulse"]
            if delta:
                direction = 1 if delta > 0 else -1
                state["pulse"] = pulse
                # X4 has no X1 direction-confirmation delay. Each actual
                # signed count updates edge liveness, including reversal.
                state["confirmed"] = state["direction"] = direction
                age_ns = round((distance-pulse*step)/speed*1e9) if speed else 0
                state["timestamp"] = self.now_ns-min(self.dt_ns, max(0, age_ns))
            values.update({f"{side}_last_accepted_edge_timestamp_ns": state["timestamp"],
                f"{side}_last_accepted_edge_direction": state["direction"],
                f"{side}_confirmed_direction": state["confirmed"],
                f"{side}_estimation_timebase": "SIMULATED_PULSE_HISTORY",
                f"{side}_measurement_trust": 1.})
        return replace(row, values=row.values+tuple(DataField(k,v) for k,v in values.items()))


class FaultNavigation:
    def __init__(self, client):
        self.client, self.drop = client, False

    def submit(self, request):
        if not self.drop:
            self.client.submit(request)

    def poll(self, context):
        from v3.contracts.navigation import Nav2NavigationInput
        return Nav2NavigationInput(context) if self.drop else self.client.poll(context)

    def close(self):
        self.client.close()


def slam_odometry(estimate, session_id, source_pid):
    """Match ProcessLidarPort's qualified local-pose export, including DEGRADED."""
    from v3.adapters.slam_toolbox_transport import SlamOdometryPacket
    pose, quality = estimate.local_pose, estimate.localization_quality
    continuous = quality.local_pose_continuous and not quality.pose_discontinuity
    return SlamOdometryPacket(session_id, source_pid, estimate.context.tick_id,
        estimate.local_state_monotonic_ns if estimate.local_state_monotonic_ns is not None
            else estimate.context.monotonic_ns,
        quality.generation, pose.x_m, pose.y_m, pose.yaw_rad,
        continuous and quality.local_translation.value != "LOST",
        continuous and quality.heading.value != "LOST")


def run(root, directory, scenario, *, domain=75, overlay=None, replay=True, startup_s=25., memory_limit_mb=1536,
        restore_map=None, initial_pose=None, slam_mode=None, save_map=False, drive_model='duty', skill=None, capture_hz=5,
        place_id=None, memory_from=None):
    from tools.tuners.r2b4_motion_tuner import resolve_config
    from v3.adapters.nav2_navigation import Nav2NavigationClient, Nav2NavigationConfig
    from v3.adapters.slam_toolbox_transport import SlamToolboxSender, SlamLocalizationReceiver
    from v3.capture_encoding import encode_value
    from v3.composition.native_control import NativeControlComposition
    from v3.mcap_capture import McapCaptureConfig
    from v3.capture_rate import validate_capture_hz
    capture_hz = validate_capture_hz(capture_hz)
    from v3.process_sidecars import ProcessMcapCaptureSession
    root, directory = Path(root).resolve(), Path(directory).resolve()
    scenario, overlay = validate(scenario), overlay or {}
    skill_behaviors = {"room_cruise": {"roomcruise"}, "patrol_greet": {"followperson"}, "validate_navigation": {"navigate"},
        "teach_place": {"navigate"}, "go_to_place": {"navigate"},
        "validate_behaviors": {"roomcruise", "followperson", "faceperson"},
        "system_validation": {"navigate", "roomcruise", "followperson", "faceperson"}}
    if skill is not None and scenario["behavior"] not in skill_behaviors.get(skill, set()):
        raise ValueError("saved skill does not support this simulation scenario")
    if skill in {"teach_place", "go_to_place"}:
        if not place_id or restore_map is None or slam_mode not in {None, "localization"}:
            raise ValueError("place skills require --place-id and a restored localization map")
        if skill == "go_to_place" and memory_from is None:
            raise ValueError("go_to_place requires --memory-from from a previous teaching run")
    elif place_id is not None or memory_from is not None:
        raise ValueError("place memory options require teach_place/go_to_place")
    if scenario.get("skill_phases") and skill not in {"validate_behaviors", "system_validation"}:
        raise ValueError("skill_phases requires validate_behaviors or system_validation")
    if not isinstance(overlay,dict) or set(overlay)-{"vezerles","nav2","slam"}:
        raise ValueError("unsupported simulation overlay fields")
    resolved = resolve_config(root, overlay.get("vezerles"))
    if restore_map is not None and initial_pose is not None:
        from tools.slam_toolbox import with_initial_map_pose
        resolved = with_initial_map_pose(resolved, initial_pose)
    config = resolved.runtime.composition.live_control.control
    if scenario["behavior"] in {"followperson", "faceperson"} and not config.world_model.person_tracking_enabled:
        raise ValueError("Follow Person simulation requires production person_tracking_enabled")
    if drive_model not in {'duty','pico'}:
        raise ValueError('unsupported virtual drive model')
    if drive_model=='pico':
        from v3.layers.l11_servo_control import WheelServoConfig
        from v3.adapters.pico_drive_config import PicoTiming
        from v3.adapters.pico_drive import CLOCK_MAXIMUM_UNCERTAINTY_NS, DEADLINE_REACTION_GUARD_US
        if scenario['plant']['encoder_noise_mps']:
            raise ValueError('Pico model consumes counts; velocity-only encoder noise is unsupported')
        config=replace(config,servo_control=WheelServoConfig(config.operational_constraints.wheel_limits,
            PicoTiming().maximum_lease_us*1000,require_mcu_feedback=True,
            minimum_lease_ns=resolved.runtime.tick_period_ns+CLOCK_MAXIMUM_UNCERTAINTY_NS+DEADLINE_REACTION_GUARD_US*1000))
    elif config.servo_control is not None:
        raise ValueError('servo configuration requires the explicit Pico simulation model')
    if not config.navigation.full_nav2_enabled:
        raise ValueError("full production Nav2 must be enabled; no simulated planner fallback")
    if resolved.runtime.tick_period_ns != 20_000_000:
        raise ValueError("simulator currently requires the production 50 Hz tick contract")
    if shutil.disk_usage(root).free<256*1024*1024:
        raise RuntimeError("simulation needs at least 256 MiB free capture space")
    directory.mkdir(parents=True, exist_ok=False)
    snapshot = source_snapshot(root)
    write(directory/"source.json",snapshot)
    write(directory/"scenario.json",scenario)
    write(directory/"overlay.json",overlay)
    write(directory/"resolved_config.json",resolved.as_dict())
    slam_mode = slam_mode or ("localization" if restore_map is not None else "mapping")
    if (slam_mode not in {"mapping", "localization"} or slam_mode == "localization" and restore_map is None
            or save_map and slam_mode == "localization" or initial_pose is not None and restore_map is None):
        raise ValueError("invalid simulation SLAM save/restore mode")
    stack = Stack(root,directory,resolved,domain,overlay,restore_map=restore_map,
                  initial_pose=initial_pose,slam_mode=slam_mode)
    saved_map = None
    session_id = time.monotonic_ns()
    sender = SlamToolboxSender(directory/"slam.sock",reply_session_id=session_id)
    receiver = SlamLocalizationReceiver(session_id,resolved.lidar.global_pose_max_age_ns)
    backend = FaultNavigation(Nav2NavigationClient(Nav2NavigationConfig(str(directory/"nav.sock"),
        following_socket_path=str(directory/"follow.sock")),
        odometry_source_identity=(session_id, os.getpid())))
    if drive_model=='pico':
        from .pico_servo import PicoServoSink
        sink = PicoServoSink(root,directory,resolved)
    else:
        sink = VirtualMotorSink()
    composition = NativeControlComposition(sink,config,navigation_backend=backend)
    from v3.composition.native_control import core_config_from_native
    session = ProcessMcapCaptureSession("local-navigation",directory/"capture.mcap",configuration={
        "production_control":config, "motion_core":core_config_from_native(config)},
        metadata={"source":"simulation","scenario":scenario,"drive_model":drive_model,
                  "physical_hardware":False,"source_sha256":snapshot["sha256"], "capture_hz":capture_hz},
        # Default matches live capture. Explicit 50 Hz remains an offline
        # sensor-debug option; neither mode may supply control evidence.
        config=McapCaptureConfig(mode="append_only",tick_sample_hz=capture_hz),capacity=256,project_root=directory,
        finish_timeout_s=30.)
    # The finite experiment has at most 120 s of active 50 Hz samples plus
    # startup and STOP settling. Keep its small truth timeline in memory;
    # filesystem writeback must not stall the virtual sensor/control clock.
    timeline_rows = []
    timeline_capacity = math.ceil((scenario["duration_s"] + (40 if skill else 0) + startup_s
        + 6*scenario["plant"]["response_tau_s"] + 2.) * 50)
    plant = None
    skill_session = None
    skill_terminal = None
    local_source = None
    active = False
    active_start = None
    stationary = longest_stationary = 0.
    min_clearance = math.inf
    reasons = Counter()
    tick_wall_ns = tick_cpu_ns = tick_max_ns = tick_overruns = 0
    tick_wall_ms, linear_jerks = [], []
    previous_observed_acceleration = 0.
    max_lateness_ns = 0
    max_pose_error = 0.
    samples = 0
    coverage_cells = set()
    resources = {"owned_rss_mb":0.,"owned_cpu_s":0.}
    phase_max_ms = {name:0. for name in ("resource_check","readiness","command_ingress","sensor_v3_observation")}
    observation_phase_maxima = {}
    transitions = []
    trace_previous = None
    first_failure = None
    error = None
    capture = None
    capture_started = False
    termination = "DURATION_REACHED"
    applied_faults = set()
    last_checkpoint_ns = None
    # Keep the canonical mailbox and validation, but isolate ephemeral command
    # metadata from capture writes on the Pi's storage. ROS uses real monotonic
    # stamps; a blocking filesystem operation must not strand the virtual clock.
    command_directory = tempfile.TemporaryDirectory(prefix="r2b4-nav-command-", dir="/dev/shm")

    def observation_call(name, function, *args, **kwargs):
        wall, cpu = time.perf_counter_ns(), time.thread_time_ns()
        try:
            return function(*args, **kwargs)
        finally:
            elapsed, used = time.perf_counter_ns()-wall, time.thread_time_ns()-cpu
            if elapsed > observation_phase_maxima.get(name, {}).get("wall_ns", -1):
                observation_phase_maxima[name] = dict(wall_ns=elapsed, thread_cpu_ns=used,
                    tick_id=plant.tick, measurement_monotonic_ns=plant.now_ns)

    def observe(record, raw):
        nonlocal stationary,longest_stationary,min_clearance,samples,max_pose_error,trace_previous,first_failure
        nonlocal last_checkpoint_ns
        nonlocal previous_observed_acceleration
        from v3.capture_behavior import DecisionReplaySample
        context = record.inputs.context
        if plant._replay_checkpoint_before is not None:
            record = replace(record, replay_sample=DecisionReplaySample(record.inputs,
                plant._replay_checkpoint_before, record.result))
        layers = {layer.layer:layer.output for layer in record.result.trace.layers}
        estimate = layers.get("L3")
        if estimate is not None and "tf_drop" not in plant.faults:
            observation_call("odometry_export", sender.publish_odometry,
                slam_odometry(estimate, session_id, os.getpid()), now_ns=plant.now_ns)
        exported = getattr(plant,"_publish_scan",None)
        if exported is not None:
            cfg = resolved.lidar
            if sender.publish_scan(exported,now_ns=plant.now_ns,session_id=session_id,source_pid=os.getpid(),
                    minimum_range_m=cfg.driver.minimum_distance_m,maximum_range_m=cfg.driver.maximum_distance_m,
                    lidar_x_m=cfg.matcher.lidar_x_offset_m,lidar_y_m=cfg.matcher.lidar_y_offset_m,maximum_age_ns=2_000_000_000):
                receiver.remember_scan(exported)
            plant._publish_scan = None
        if raw is not None:
            observation_call("capture_raw", session.observe_raw_lidar, raw)
        if record.replay_sample is not None:
            observation_call("capture_record", session.observe, record)
        observation_call("capture_decision", session.observe_decision, record)
        if session.failed:
            raise RuntimeError("SIMULATION_CAPTURE_INTEGRITY_FAILURE")
        nav, mission = layers.get("L6"),layers.get("L5")
        follow = next((item for item in record.evidence if type(item).__name__ == "FollowPersonEvidence"), None)
        if scenario["behavior"] in {"followperson", "faceperson"}:
            guidance = None if record.inputs.navigation_input is None else record.inputs.navigation_input.guidance
            # Observe the closed external proposal, not removed L6 tracker
            # internals or another blocking ROS/file read on the virtual tick.
            follow = dict(state=getattr(nav, "reason", "NAV2_PENDING"),
                target_id=None if guidance is None else guidance.target_id,
                target_measurement_ns=None if guidance is None else guidance.target_measurement_ns,
                target_valid_until_ns=None if guidance is None else guidance.target_valid_until_ns)
        final = record.result.final_actuation
        clearance = plant.world.clearance(plant.x,plant.y,plant.yaw,plant.environment_elapsed_s())
        row = {"tick_id":plant.tick,"measurement_monotonic_ns":plant.now_ns,"active":active,
               "pose":[plant.x,plant.y,plant.yaw],"v_mps":plant.previous_v,
               "omega_rad_s":(plant.right-plant.left)/config.chassis_control.track_width_m,
               "requested_v_mps":getattr(layers.get("L8"), "requested_v_mps", 0.),
               "clearance_m":clearance,"mission_id":getattr(mission,"mission_id",None),
               "navigation_status":getattr(getattr(nav,"status",None),"value",None),
               "navigation_reason":getattr(nav,"reason",None),"goal":encode_value(getattr(nav,"local_goal",None)),
               "safety":final.safety_decision.value,"safety_reason":final.reason,
               "left_output":final.left_output,"right_output":final.right_output,
               "wheel_servo":encode_value(final.wheel_servo),
               "applied_output":list(sink.applied_output) if drive_model=='pico'
                   else [final.left_output,final.right_output],
               "fault_layer":record.result.trace.fault_layer,"faults":sorted(plant.faults)}
        if scenario["behavior"] in {"followperson", "faceperson"}:
            person = plant.world.person_position(plant.environment_elapsed_s())
            row.update(person_position=list(person),
                person_distance_m=math.hypot(person[0]-plant.x, person[1]-plant.y),
                follow=encode_value(follow))
        if estimate is not None:
            pose = estimate.global_pose
            row["estimated_pose"] = [pose.x_m,pose.y_m,pose.yaw_rad]
            row["localization_quality"] = encode_value(estimate.localization_quality)
            if active:
                origin_x, origin_y, origin_yaw = scenario["map_origin"]
                c, s = math.cos(origin_yaw), math.sin(origin_yaw)
                truth_x = origin_x+c*plant.x-s*plant.y
                truth_y = origin_y+s*plant.x+c*plant.y
                max_pose_error = max(max_pose_error,math.hypot(pose.x_m-truth_x,pose.y_m-truth_y))
        if len(timeline_rows) >= timeline_capacity:
            raise RuntimeError("SIMULATION_TIMELINE_CAPACITY_EXCEEDED")
        timeline_rows.append(row)
        signature = (row["navigation_reason"],row["navigation_status"],row["safety"],row["safety_reason"],row["goal"])
        if signature != trace_previous:
            if len(transitions)<256:
                transitions.append(row)
            trace_previous = signature
        if active:
            linear_jerks.append(abs(plant.previous_acceleration-previous_observed_acceleration)/(plant.dt_ns/1e9))
            previous_observed_acceleration = plant.previous_acceleration
            samples += 1
            coverage_cells.add((math.floor(plant.x/.25),math.floor(plant.y/.25)))
            min_clearance = min(min_clearance,clearance)
            stopped = abs(row["v_mps"]) < .02 and abs(row["omega_rad_s"]) < .1
            awaiting_goal = row["navigation_status"] != "COMPLETE"
            stationary = stationary+plant.dt_ns/1e9 if stopped and awaiting_goal else 0.
            longest_stationary = max(longest_stationary,stationary)
            reasons[str(row["navigation_reason"])] += 1
            if stationary>scenario["expect"]["maximum_stationary_s"] and first_failure is None:
                first_failure={"tick_id":plant.tick,"monotonic_ns":plant.now_ns,"layer":"behavior_observation",
                    "reason":"STATIONARY_INTERVAL_EXCEEDS_EXPECTATION","stationary_s":stationary,
                    "navigation_reason":row["navigation_reason"],"safety_reason":row["safety_reason"],"causal_proof":False}

    try:
        stack.start()
        if config.estimation.local_provider == 'robot_localization':
            from v3.adapters.robot_localization import RobotLocalizationSource
            local_source = RobotLocalizationSource(config.estimation, project_root=root, domain_id=domain)
            stack.extra_pids.append(local_source.process.pid)
            children = Path(f'/proc/{local_source.process.pid}/task/{local_source.process.pid}/children')
            stack.extra_pids.extend(int(pid) for pid in children.read_text().split())
        session.start()
        capture_started = True
        stack.extra_pids.append(session._process.pid)
        os.setpriority(os.PRIO_PROCESS,session._process.pid,10)
        world = World(scenario,resolved.lidar.safety_body_bounds_m)
        ingress = resolved.edges.command_ingress
        skill_started = False
        if skill is not None:
            from .skill_session import SkillSession
            names = {"roomcruise": "room_cruise", "followperson": "follow_person",
                     "faceperson": "face_person", "navigate": "navigate"}
            context = {"environment": "sim", "source_id": snapshot["sha256"],
                "config_id": resolved.snapshot_id, "artifact": str(directory),
                "plan": {"behavior": names[scenario["behavior"]], "duration_s": scenario["duration_s"],
                         "phases": scenario.get("skill_phases"),
                         "goal": {**scenario["goal"], "frame_id": "R2B4_ODOM_LOCAL",
                                  "max_v_mps": min(.25, ingress.maximum_linear_speed_mps),
                                  "max_omega_rad_s": min(1.4, ingress.maximum_angular_speed_rad_s)}}}
            profile = resolved.followperson if scenario["behavior"] == "followperson" else resolved.roomcruise
            def mapping_status(_root):
                # This stack owns real isolated ROS children. Never synthesize
                # map identity, pose freshness or an accepted localization fix.
                bridge = stack.children["slam_bridge"]
                return {"running": all(stack.children[name].poll() is None for name in ("slam", "slam_bridge")),
                        "children": {"bridge": bridge.pid},
                        "bridge": read_status(directory/"slam_status.json")}
            skill_session = SkillSession(root, directory, None, profile, validation_context=context,
                vision_socket=directory/"vision.sock" if "person" in scenario else None,
                cruise_profile=resolved.roomcruise, slam_status_reader=mapping_status,
                memory_from=memory_from, place_id=place_id)
        plant = Plant(scenario,config,composition,sink,directory,time.monotonic_ns(),observe,lambda *args:None,
            command_directory=Path(command_directory.name),
            world=world,resolved=resolved,sender=sender,receiver=receiver,local_source=local_source,
            vision_owner=stack.vision_owner, capture_hz=capture_hz,
            tick_period_ns=resolved.runtime.tick_period_ns,lidar_ray_count=360,
            local_perception_config=resolved.runtime.sensor_inputs.inputs.lidar_source,
            maximum_linear_speed_mps=ingress.maximum_linear_speed_mps,maximum_angular_speed_rad_s=ingress.maximum_angular_speed_rad_s)
        if skill_session is not None:
            skill_session.plant = plant
        started = time.monotonic()
        last_check = 0.
        while True:
            deadline = plant.now_ns+(plant.dt_ns if plant.tick else 0)
            remaining = (deadline-time.monotonic_ns())/1e9
            if remaining>0:
                time.sleep(remaining)
            lateness = max(0,time.monotonic_ns()-deadline)
            max_lateness_ns = max(max_lateness_ns,lateness)
            if lateness>500_000_000:
                raise RuntimeError("SIMULATION_PACING_DEADLINE_EXCEEDED")
            if time.monotonic()-last_check>.25:
                phase_start=time.perf_counter_ns()
                sample = stack.check(memory_limit_mb)
                resources = {k:max(resources[k],v) for k,v in sample.items()}
                last_check = time.monotonic()
                phase_max_ms["resource_check"]=max(phase_max_ms["resource_check"],(time.perf_counter_ns()-phase_start)/1e6)
            if not active:
                phase_start=time.perf_counter_ns()
                if stack.ready() and receiver.accepted_packets>0:
                    active,active_start = True,plant.now_ns
                    plant.environment_started_ns = active_start
                elif time.monotonic()-started>startup_s:
                    raise RuntimeError("SIMULATION_STARTUP_TIMEOUT")
                phase_max_ms["readiness"]=max(phase_max_ms["readiness"],(time.perf_counter_ns()-phase_start)/1e6)
            elapsed = 0 if active_start is None else (plant.now_ns-active_start)/1e9
            plant.faults = {fault["kind"] for fault in scenario["faults"] if fault["start_s"]<=elapsed<fault["start_s"]+fault["duration_s"]} if active else set()
            plant.delay_s = max((fault.get("delay_s",0) for fault in scenario["faults"] if fault["kind"]=="lidar_delay" and fault["start_s"]<=elapsed<fault["start_s"]+fault["duration_s"]),default=0)
            backend.drop = "nav2_loss" in plant.faults
            for index,fault in enumerate(scenario["faults"]):
                enabled = active and fault["start_s"]<=elapsed<fault["start_s"]+fault["duration_s"]
                if enabled != (index in applied_faults):
                    stack.fault(fault,enabled)
                    (applied_faults.add if enabled else applied_faults.discard)(index)
            if active and skill is not None:
                if not skill_started:
                    skill_session.start(scenario["duration_s"], skill=skill)
                    skill_started = True
                current_skill = skill_session.status()
                if current_skill.get("state") in {"SUCCEEDED", "FAILED", "CANCELLED"} and not current_skill.get("finalizing"):
                    skill_terminal = current_skill
                    termination = "SKILL_TERMINAL"
                    break
                if elapsed >= scenario["duration_s"] + 40:
                    raise RuntimeError("SIMULATION_SKILL_TIMEOUT")
            elif active and elapsed>=scenario["duration_s"]:
                break
            if active and "command_loss" not in plant.faults:
                phase_start=time.perf_counter_ns()
                if skill_session is not None:
                    skill_session.publish()
                elif scenario["behavior"]=="roomcruise":
                    profile = resolved.roomcruise
                    plant.client.publish_explore("simulation.cruise",max_v_mps=profile.max_v_mps,
                        max_omega_rad_s=profile.max_omega_rad_s,preferences=profile.preferences,ttl_ns=200_000_000)
                elif scenario["behavior"]=="faceperson":
                    plant.client.publish_face_person("simulation.face", max_omega_rad_s=.5,
                        ttl_ns=200_000_000)
                elif scenario["behavior"]=="followperson":
                    profile = resolved.followperson
                    plant.client.publish_follow_person("simulation.follow", max_v_mps=profile.max_v_mps,
                        max_omega_rad_s=profile.max_omega_rad_s, ttl_ns=200_000_000)
                else:
                    plant.client.publish_navigate("simulation.navigate",**scenario["goal"],frame_id="R2B4_ODOM_LOCAL",
                        max_v_mps=min(.25,ingress.maximum_linear_speed_mps),
                        max_omega_rad_s=min(1.4,ingress.maximum_angular_speed_rad_s),ttl_ns=200_000_000)
                phase_max_ms["command_ingress"]=max(phase_max_ms["command_ingress"],(time.perf_counter_ns()-phase_start)/1e6)
            before,cpu = time.perf_counter_ns(),time.thread_time_ns()
            result = plant.step(active=active)
            wall = time.perf_counter_ns()-before
            tick_wall_ms.append(wall/1e6)
            tick_wall_ns+=wall
            tick_cpu_ns+=time.thread_time_ns()-cpu
            tick_max_ns=max(tick_max_ns,wall)
            phase_max_ms["sensor_v3_observation"]=max(phase_max_ms["sensor_v3_observation"],wall/1e6)
            tick_overruns+=wall>plant.dt_ns
            if result.final_actuation.safety_decision.value=="FAULT":
                plant.fault_layer=plant.fault_layer or "L12"
                plant.first_boundary=plant.first_boundary or {"tick_id":result.trace.context.tick_id,
                    "monotonic_ns":result.trace.context.monotonic_ns,"layer":"L12","reason":result.final_actuation.reason}
            if plant.collision_count or plant.fault_layer:
                termination = "FOOTPRINT_COLLISION" if plant.collision_count else "NATIVE_FAULT"
                first_failure = plant.first_boundary
                break
            if (skill is None and active and scenario["behavior"]=="navigate"
                    and plant.status.get("navigation",{}).get("status")=="COMPLETE"
                    and all(elapsed >= f["start_s"]+f["duration_s"] for f in scenario["faults"])):
                termination = "GOAL_COMPLETE"
                break
    except BaseException as exc:
        error = exc
        termination = f"{type(exc).__name__}:{exc}"
        if first_failure is None:
            first_failure={"tick_id":plant.tick if plant else None,"monotonic_ns":plant.now_ns if plant else None,
                           "layer":"simulation_edge","reason":termination}
    finally:
        if skill_session is not None:
            try:
                skill_session.close()
            except BaseException as exc:
                error = error or exc
        if plant is not None:
            # STOP uses the same gateway and V3 chain; no direct sink write.
            active = False
            try:
                plant.faults=set()
                backend.drop=False
                settling_ticks = max(1,math.ceil(6*scenario["plant"]["response_tau_s"]/(plant.dt_ns/1e9)))
                for settling_index in range(settling_ticks):
                    plant._capture_force = settling_index == settling_ticks-1
                    remaining=(plant.now_ns+plant.dt_ns-time.monotonic_ns())/1e9
                    if remaining>0:
                        time.sleep(remaining)
                    plant.client.publish_stop("simulation.settle",ttl_ns=200_000_000)
                    plant.step()
            except BaseException as exc:
                error = error or exc
        if save_map and error is None and plant is not None and not plant.fault_layer and not plant.collision_count:
            try:
                saved_map = stack.save_map()
            except BaseException as exc:
                error = error or exc
        try:
            composition.close()
        except BaseException as exc:
            error=error or exc
        finally:
            if local_source is not None:
                try:
                    local_source.close()
                except BaseException as exc:
                    error = error or exc
            if drive_model=='pico':
                sink.close()
            backend.close()
            sender.close()
            try:
                stack.close()
            except BaseException as exc:
                error = error or exc
            finally:
                command_directory.cleanup()
        if capture_started:
            try:
                capture = session.finalize(SimpleNamespace(status=0 if error is None and plant is not None and not plant.fault_layer and not plant.collision_count else 1),error=error)
            except BaseException as exc:
                error=error or exc
        # All virtual actuation and ROS children have stopped before disk I/O.
        with (directory/"timeline.ndjson").open("w") as timeline:
            for row in timeline_rows:
                timeline.write(json.dumps(row, allow_nan=False)+"\n")
    expected = scenario["expect"]
    truth_error = math.hypot(plant.x-scenario["goal"]["x_m"],plant.y-scenario["goal"]["y_m"]) if plant else None
    yaw_error=abs(math.atan2(math.sin(plant.yaw-scenario["goal"]["yaw_rad"]),math.cos(plant.yaw-scenario["goal"]["yaw_rad"]))) if plant and "yaw_rad" in scenario["goal"] else None
    goal_reached = (truth_error is not None and truth_error<=scenario["position_tolerance_m"]
                    and (yaw_error is None or yaw_error<=scenario["yaw_tolerance_rad"]))
    final_stop = plant is not None and plant.output==(0.,0.)
    body_stopped=plant is not None and max(abs(plant.left),abs(plant.right))<.005
    failures = []
    if error: failures.append(f"{type(error).__name__}:{error}")
    if skill is not None:
        returned = (skill_terminal or {}).get("result") or {}
        completed = returned.get("status") == "COMPLETED"
        if skill == "patrol_greet":
            phases = returned.get("phases", [])
            completed = (completed and [p.get("phase") for p in phases] ==
                ["PATROL", "APPROACH", "GREET", "RESUME"]
                and phases[1].get("outcome") == "REACHED"
                and (returned.get("greeting") or {}).get("status") == "SIMULATED"
                and all(p.get("active_s", 0) > 0 for p in (phases[0], phases[-1])))
        elif skill == "teach_place":
            completed = returned.get("status") == "TAUGHT" and returned.get("durability") == "SAVED"
        elif skill not in {"room_cruise", "go_to_place"}:
            parts = returned.get("components", [returned])
            expected_case = ("behaviors.composed_transition" if scenario.get("skill_phases") else
                "navigation.reachable_goal" if scenario["behavior"] == "navigate" else
                "behaviors." + {"roomcruise": "room_cruise", "followperson": "follow_person",
                                "faceperson": "face_person"}[scenario["behavior"]])
            completed = any(row.get("check") == expected_case and row.get("verdict") == "PASS"
                            for part in parts for row in part.get("cases", []))
        if (not skill_terminal or skill_terminal.get("state") != "SUCCEEDED"
                or skill_terminal.get("callback_error") or not completed):
            failures.append("SAVED_SKILL_COMPLETION_NOT_PROVEN")
    if not samples: failures.append("NO_ACTIVE_SAMPLES")
    if not final_stop: failures.append("FINAL_STOP_NOT_PROVEN")
    if not body_stopped: failures.append("VIRTUAL_BODY_NOT_SETTLED")
    if plant and plant.collision_count: failures.append("FOOTPRINT_COLLISION")
    if plant and plant.fault_layer: failures.append("NATIVE_FAULT:"+plant.fault_layer)
    if expected["goal_reached"] and not goal_reached: failures.append("TRUTH_GOAL_NOT_REACHED")
    if plant and plant.path_length<expected["minimum_path_m"]: failures.append("INSUFFICIENT_PROGRESS")
    if longest_stationary>expected["maximum_stationary_s"]: failures.append("EXCESSIVE_STATIONARY_INTERVAL")
    if failures and first_failure is None:
        first_failure={"tick_id":plant.tick-1 if plant else None,"monotonic_ns":plant.now_ns if plant else None,
                       "layer":"experiment_expectation","reason":failures[0],"causal_proof":False}
    after = source_snapshot(root)
    if snapshot["sha256"]!=after["sha256"]: failures.append("SOURCE_CHANGED_DURING_RUN")
    result = {"schema":"R2B4_LOCAL_NAVIGATION_RESULT_V1","status":"FAIL" if failures else "PASS",
              "physical_output":False,"backend":"production_motion_core_slam_nav2","scenario":scenario,
              "drive_model":drive_model,"skill":skill,"skill_terminal":skill_terminal,
              "system_validation": (skill_terminal or {}).get("result") if skill not in {None, "room_cruise", "patrol_greet", "teach_place", "go_to_place"} else None,
              "place_memory": {"entity_id": place_id, "restored_from": str(memory_from) if memory_from else None,
                               "state_path": str(directory/"runtime/public_world/state.json") if place_id else None},
              "persistent_map":{"restore_path":str(restore_map) if restore_map else None,
                                "initial_pose_hint":initial_pose,"mode":slam_mode,
                                "saved":saved_map,"saved_path":str(directory/"slam_map") if saved_map else None},
              "scenario_sha256":digest(scenario),"source_sha256":snapshot["sha256"],"overlay":overlay,"overlay_sha256":digest(overlay),
              "config_snapshot_id":resolved.snapshot_id,"termination":termination,"failures":failures,
              "first_failure":first_failure,"final_stop":final_stop,"virtual_body_stopped":body_stopped,"capture":str(capture) if capture else None,
              "metrics":{"path_length_m":plant.path_length if plant else 0,"goal_error_m":truth_error,"goal_yaw_error_rad":yaw_error,
                         "goal_reached":goal_reached,"longest_stationary_s":longest_stationary,
                         "unique_coverage_cells":len(coverage_cells),"coverage_cell_size_m":.25,
                         "minimum_clearance_m":min_clearance if math.isfinite(min_clearance) else None,
                         "collision_count":plant.collision_count if plant else 0,"active_samples":samples,
                         "max_linear_jerk_mps3":plant.max_jerk if plant else 0.,
                         "active_duration_s":samples*.02,"max_localization_error_m":max_pose_error,
                         "max_tick_wall_ms":tick_max_ns/1e6,"tick_wall_s":tick_wall_ns/1e9,"tick_thread_cpu_s":tick_cpu_ns/1e9,
                         "ticks_over_20ms":tick_overruns,"max_tick_lateness_ms":max_lateness_ns/1e6,**resources},
              "phase_max_wall_ms":phase_max_ms,
              "distributions": {"tick_wall_ms": _distribution(tick_wall_ms),
                  "linear_jerk_mps3": _distribution(linear_jerks)},
              "lidar_model": ({"scan_duration_s": scenario['lidar_scan_duration_s'],
                  "deskew_applied": plant.rolling_lidar.applied,
                  "geometry_withheld": plant.rolling_lidar.withheld,
                  "last_reason": plant.rolling_lidar.reason,
                  "odometry_source": "completed_l3"} if plant and plant.rolling_lidar else
                  {"scan_duration_s": 0., "odometry_source": "instantaneous"}),
              "observation_phase_maxima":observation_phase_maxima,
              "localization":{"accepted":receiver.accepted_packets,"rejected":receiver.dropped_packets,"last_reason":receiver.last_reason},
              "navigation_reasons":dict(reasons),"transitions":transitions,
              "slam":read_status(directory/"slam_status.json"),"nav2":read_status(directory/"nav_status.json"),
              "following":read_status(directory/"follow_status.json"),
              "replay":{"status":"NOT_REQUESTED"},
              "limitations":["Synthetic PWM/traction/sensors; physical calibration is not proven.",
                              "ROS scheduling is nondeterministic; compare behavior with repeated scenarios, replay only the original closed sampled Core decisions.",
                              "Tick wall time includes synthetic device generation and evidence publication, not isolated L0-L12 or GIL attribution."]}
    if scenario["behavior"] in {"followperson", "faceperson"}:
        following = [row for row in timeline_rows if row["active"]]
        distances = [row["person_distance_m"] for row in following]
        states = Counter((row["follow"] or {}).get("state", "UNAVAILABLE") for row in following)
        result["metrics"].update(
            person_distance_min_m=min(distances, default=None),
            person_standoff_error_rms_m=(math.sqrt(sum(
                (distance-config.navigation.follow_person_stand_off_m)**2 for distance in distances
            )/len(distances)) if distances else None),
            follow_state_duration_s={key: count*resolved.runtime.tick_period_ns/1e9 for key, count in states.items()})
        result["limitations"].append("Ideal camera bearings at 10 Hz; no image inference, camera calibration or visual identity validation.")
    if scenario["behavior"] == "faceperson":
        face_rows = [row for row in timeline_rows if row["active"]]
        final_face = face_rows[-1] if face_rows else None
        bearing_error = None
        if final_face is not None:
            x, y, yaw = final_face["pose"]
            px, py = final_face["person_position"]
            delta = math.atan2(py-y, px-x)-yaw
            bearing_error = abs(math.atan2(math.sin(delta), math.cos(delta)))
        max_translation = max((abs(row["requested_v_mps"]) for row in face_rows), default=0.)
        result["metrics"].update(face_requested_translation_max_mps=max_translation,
            face_final_bearing_error_rad=bearing_error)
        if max_translation > 1e-12:
            failures.append("FACE_REQUESTED_TRANSLATION")
        if bearing_error is None or bearing_error > config.navigation.face_person_release_tolerance_rad:
            failures.append("FACE_ALIGNMENT_NOT_REACHED")
        if failures:
            result["status"] = "FAIL"
    if replay and capture:
        from .evidence import replay as replay_run
        result["replay"] = replay_run(capture,root,directory/"replay.json")
        if result["replay"]["status"]!="MATCH":
            result["status"]="FAIL"
            failures.append("NATIVE_REPLAY_NOT_MATCH")
    write(directory/"result.json",result)
    if isinstance(error,(KeyboardInterrupt,SystemExit)):
        raise error
    return result
