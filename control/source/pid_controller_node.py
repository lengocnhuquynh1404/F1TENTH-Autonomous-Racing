#!/usr/bin/env python3
"""F2 V3 pre-closed CSV trajectory tracking for AutoDRIVE / ROS 2 Humble.

Adaptive Pure Pursuit + feedforward speed PID. IPS and IMU are read directly
and their receipt ages are checked independently. The existing TF broadcaster
can remain running for RViz, but is not used as the control pose source.
"""
import csv
import math
import time
from collections import deque
from pathlib import Path as FilePath

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from nav_msgs.msg import Path


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('Invalid IMU quaternion')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def load_csv(filename, speed_min=0.05, speed_max=3.0):
    """Accept index,x,y,yaw_rad[,speed] or x,y,yaw (radians)."""
    points, headings, speeds = [], [], []
    with FilePath(filename).expanduser().open(newline='') as f:
        for lineno, row in enumerate(csv.reader(f), 1):
            if not row or not any(s.strip() for s in row):
                continue
            if row[0].strip().lower().lstrip('\ufeff') in ('index', 'i', 'x'):
                continue
            try:
                if len(row) in (4, 5):
                    x, y, yaw = map(float, row[1:4])
                    speed = float(row[4]) if len(row) == 5 and row[4].strip() else None
                elif len(row) == 3:
                    x, y, yaw = map(float, row)
                    speed = None
                else:
                    raise ValueError('expected 3, 4 or 5 columns')
                if not all(map(math.isfinite, (x, y, yaw))):
                    raise ValueError('non-finite waypoint')
                if speed is not None and (not math.isfinite(speed) or not speed_min <= speed <= speed_max):
                    raise ValueError('invalid target speed')
            except ValueError as exc:
                raise ValueError(f'{filename}:{lineno}: {exc}') from exc
            if points and math.dist(points[-1], (x, y)) < 1e-6:
                continue
            points.append((x, y)); headings.append(yaw); speeds.append(speed)
    if len(points) < 5:
        raise ValueError('At least five distinct waypoints required')
    if any(s is not None for s in speeds) and any(s is None for s in speeds):
        raise ValueError('Incomplete speed profile')
    p = np.asarray(points, dtype=float)
    if all(abs(h) < 1e-9 for h in headings):
        d = np.diff(p, axis=0)
        h = np.arctan2(d[:,1], d[:,0]); headings = np.r_[h, h[-1]]
    return p, np.asarray(headings), None if speeds[0] is None else np.asarray(speeds)


class MapCheck:
    """Sample segment centers on the original trinary occupancy map.
    This is a geometric screening check, NOT a swept vehicle footprint test.
    """
    def __init__(self, filename):
        path = FilePath(filename).expanduser()
        cfg = yaml.safe_load(path.read_text())
        if str(cfg.get('mode', 'trinary')).lower() != 'trinary':
            raise ValueError('MapCheck supports trinary maps only')
        self.res = float(cfg['resolution'])
        self.ox, self.oy, self.rot = map(float, cfg['origin'])
        if self.res <= 0:
            raise ValueError('Invalid map resolution')
        image = np.asarray(Image.open(path.parent / cfg['image']).convert('L'), dtype=float)
        prob = image / 255.0 if cfg.get('negate', 0) else 1.0 - image / 255.0
        free = prob < float(cfg.get('free_thresh', 0.196))
        self.h, self.w = free.shape
        self.clearance = distance_transform_edt(np.pad(free, 1, constant_values=False))[1:-1,1:-1] * self.res

    def body_minimum(self, pos, yaw):
        # Approximate rear-axle footprint, same dimensions as offline V3 check.
        xx, yy = np.meshgrid(np.linspace(-.08,.42,31),np.linspace(-.135,.135,19))
        c,s = math.cos(yaw),math.sin(yaw)
        qx = pos[0]+c*xx-s*yy-self.ox
        qy = pos[1]+s*xx+c*yy-self.oy
        c,s = math.cos(self.rot),math.sin(self.rot)
        col = np.floor((c*qx+s*qy)/self.res).astype(int)
        row = self.h-1-np.floor((-s*qx+c*qy)/self.res).astype(int)
        if np.any((col<0)|(col>=self.w)|(row<0)|(row>=self.h)):
            return 0.0
        return float(self.clearance[row,col].min())

    def minimum(self, pts):
        minimum = math.inf
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(math.ceil(math.dist(a,b) / (self.res/2))))
            q = np.linspace(a,b,n+1) - [self.ox,self.oy]
            c, s = math.cos(self.rot), math.sin(self.rot)
            col = np.floor((c*q[:,0]+s*q[:,1])/self.res).astype(int)
            row = self.h-1-np.floor((-s*q[:,0]+c*q[:,1])/self.res).astype(int)
            if np.any((col<0)|(col>=self.w)|(row<0)|(row>=self.h)):
                return 0.0
            minimum = min(minimum, float(self.clearance[row,col].min()))
        return minimum


def validated_closed_loop(p, h, speeds, checker, min_clearance, max_curv):
    """Preserve the supplied closed CSV geometry, never generate a new bridge."""
    if math.dist(p[0], p[-1]) > 1e-6:
        raise ValueError('V3 requires a CSV with repeated start at end')
    if abs(angle(h[-1]-h[0])) > 0.05:
        raise ValueError('Closed CSV endpoint yaw mismatch')
    p = p[:-1].copy()
    speeds = None if speeds is None else speeds[:-1]
    d = np.roll(p,-1,axis=0)-p
    lengths = np.linalg.norm(d,axis=1)
    if np.any(lengths < 1e-6) or np.max(lengths)>0.075:
        raise ValueError('Invalid closed path spacing')
    headings = np.arctan2(d[:,1],d[:,0])
    turns = np.abs(np.arctan2(np.sin(headings-np.roll(headings,1)),np.cos(headings-np.roll(headings,1))))
    kappa = float(np.max(turns/((lengths+np.roll(lengths,1))/2)))
    clearance = checker.minimum(np.vstack([p,p[0]]))
    if clearance+1e-9<min_clearance or kappa>max_curv:
        raise ValueError(f'Closed path invalid: center={clearance:.3f} curvature={kappa:.3f}')
    info = f'PRE-CLOSED CSV PRESERVED: {len(p)} unique points; center={clearance:.3f}m; curvature={kappa:.3f} 1/m; no bridge regenerated'
    return p,speeds,info


def soft_throttle_limit(speed, target, margin, max_throttle):
    """Taper available forward throttle before the existing hard overspeed guard."""
    start = 0.80 * target
    end = target + 0.80 * margin
    return max_throttle * clamp((end - speed) / max(end - start, 1e-6), 0.0, 1.0)


class PID:
    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous = None
        self.correction = 0.0

    def update(self, error, dt, kp, ki, kd, ff, max_throttle):
        dt = max(dt,0.01)
        integral = clamp(self.integral+error*dt,-1.0,1.0)
        derivative = 0.0 if self.previous is None else (error-self.previous)/dt
        raw = kp*error+ki*integral+kd*derivative
        if not ((ff+raw > max_throttle and error>0) or (ff+raw < 0 and error<0)):
            self.integral = integral
        self.previous = error
        self.correction = kp*error+ki*self.integral+kd*derivative
        return self.correction


class PIDControllerNode(Node):
    def __init__(self):
        super().__init__('pid_controller_node')
        defaults = dict(
            path_source='csv', path_csv='~/autodrive_ws/waypoints_f2_v3_closed/closed_path.csv',
            map_yaml='~/autodrive_ws/F1tenth_Map/f2.yaml', map_frame='map',
            vehicle_frame='f1tenth_1', path_topic='/smoothed_path',
            ips_topic='/autodrive/f1tenth_1/ips', imu_topic='/autodrive/f1tenth_1/imu',
            steering_topic='/autodrive/f1tenth_1/steering_command',
            throttle_topic='/autodrive/f1tenth_1/throttle_command',
            enable_motion=False, control_frequency=10.0, max_tf_age_sec=1.5,
            slowdown_start_sec=0.8, max_sensor_skew_sec=0.5,
            min_map_clearance_m=0.20, loop_path=True, loop_bridge_mode='straight',
            loop_max_trim=12, loop_max_kink_rad=0.44, loop_curvature_margin=0.8,
            wheelbase_m=0.33, max_steering_angle_rad=0.5236, steering_sign=1.0,
            max_steering_rate=2.0, min_lookahead_m=1.3, lookahead_speed_gain=1.0,
            lookahead_curve_gain=0.6, lookahead_floor_m=0.7, lookahead_curve_window_m=0.8,
            latency_compensation=True, max_prediction_sec=0.4,
            speed_history_len=8, speed_window_sec=1.5, max_plausible_speed=6.0,
            overspeed_margin_mps=0.12, overspeed_hold_sec=0.6,
            curvature_sample_m=0.5, min_live_body_clearance_m=0.05,
            throttle_feedback_topic='/autodrive/f1tenth_1/throttle',
            max_feedback_age_sec=0.7, max_feedback_excess=0.03,
            max_feedback_excess_sec=0.5,
            base_speed=0.9, min_speed=0.45, curvature_gain=1.0,
            speed_lookahead_m=1.2, lookahead_curvature_pts=10,
            kp_speed=0.25, ki_speed=0.02, kd_speed=0.02,
            throttle_feedforward_per_mps=0.16, max_throttle=0.25, max_throttle_rate=0.5,
            csv_speed_min=0.05, csv_speed_max=3.0, max_tracking_error_m=0.20,
            max_heading_error_rad=1.0, lap_trigger_radius=0.45,
            lap_exit_radius_factor=4.0, min_lap_time=8.0,
            debug_logging=False, debug_period=0.5)
        for k,v in defaults.items():
            self.declare_parameter(k,v)
        self.cfg = {k:self.get_parameter(k).value for k in defaults}
        c = self.cfg
        self.validate(c)
        if c['enable_motion']:
            raise ValueError('V3 startup requires enable_motion=false')
        self.live = {'enable_motion','base_speed','min_speed','curvature_gain','max_throttle',
                     'kp_speed','ki_speed','kd_speed','throttle_feedforward_per_mps',
                     'min_lookahead_m','lookahead_floor_m','lookahead_curve_gain',
                     'debug_logging','debug_period'}
        self.steering_pub = self.create_publisher(Float32,c['steering_topic'],10)
        self.throttle_pub = self.create_publisher(Float32,c['throttle_topic'],10)
        self.path_pub = self.create_publisher(Path,c['path_topic'],10)
        self.points = None
        self.profile = None
        self.path_ready = False
        try:
            if c['path_source'] != 'csv' or not c['loop_path']:
                raise ValueError('This F2 version requires path_source=csv and loop_path=true')
            p,h,sp = load_csv(c['path_csv'],c['csv_speed_min'],c['csv_speed_max'])
            checker = MapCheck(c['map_yaml'])
            clearance = checker.minimum(p)
            self.get_logger().info(f'Loaded {len(p)} input waypoints; input clearance={clearance:.3f}m')
            if clearance+1e-9 < c['min_map_clearance_m']:
                raise ValueError('Original trajectory failed map clearance check')
            self.checker = checker
            self.points,self.profile,info = validated_closed_loop(p,h,sp,checker,c['min_map_clearance_m'],
                c['loop_curvature_margin']*math.tan(c['max_steering_angle_rad'])/c['wheelbase_m'])
            self.get_logger().info(info)
            d = np.roll(self.points,-1,axis=0)-self.points
            self.seglen = np.linalg.norm(d,axis=1)
            self.headings = np.arctan2(d[:,1],d[:,0])
            self.arc = np.r_[0.0,np.cumsum(self.seglen)]
            self.length = float(self.arc[-1])
            self.path_ready = True
            self.get_logger().info(f'Trajectory loaded from CSV: {c["path_csv"]} | closed length={self.length:.2f}m')
        except Exception as exc:
            self.get_logger().error(f'PATH INVALID - motion blocked: {exc}')
        self.pos = None; self.yaw = None; self.ips_stamp = None; self.imu_stamp = None
        self.history = deque(maxlen=c['speed_history_len'])
        self.speed = 0.0; self.speed_fast = 0.0; self.last_pid_sample = None
        self.pid = PID(); self.steer = 0.0; self.throttle = 0.0
        self.idx = None; self.last_tick = None; self.last_log = -math.inf
        self.status = None; self.lap = 0; self.lap_start = None
        self.lap_progress = 0.0; self.prev_arc = None; self.away = False; self.best_lap = None
        self.last_lap = None; self.total_lap_time = 0.0
        self.tracking_fault = False
        self.throttle_feedback = None; self.feedback_stamp = None
        self.feedback_excess_since = None; self.overspeed_until = -math.inf
        qos = QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.ips_sub = self.create_subscription(Point,c['ips_topic'],self.ips_callback,qos)
        self.imu_sub = self.create_subscription(Imu,c['imu_topic'],self.imu_callback,qos)
        self.feedback_sub = self.create_subscription(Float32,c['throttle_feedback_topic'],self.feedback_callback,qos)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.control_timer = self.create_timer(1.0/c['control_frequency'],self.control)
        self.path_timer = self.create_timer(1.0,self.publish_path)
        self.get_logger().info('F2 V3.4 + Clean Lap Report ready for dry run. enable_motion=false sends zero commands; check sensor ages before arming.')
        self.report_laps()
        self.lap_report_timer = self.create_timer(2.0,self.report_laps)

    @staticmethod
    def validate(c):
        for k,v in c.items():
            if isinstance(v,float) and not math.isfinite(v):
                raise ValueError(f'{k} must be finite')
        if not (0 <= c['min_speed'] <= c['base_speed'] <= 20.0):
            raise ValueError('Require 0 <= min_speed <= base_speed <= 20')
        if not (0 < c['slowdown_start_sec'] < c['max_tf_age_sec']):
            raise ValueError('Invalid sensor age limits')
        if not (0 < c['max_throttle'] <= 1 and 0 < c['max_steering_angle_rad'] < math.pi/2):
            raise ValueError('Invalid command limits')
        if not (0 < c['lookahead_floor_m'] <= c['min_lookahead_m']):
            raise ValueError('Invalid lookahead limits')
        if c['steering_sign'] not in (-1.0,1.0):
            raise ValueError('steering_sign must be +/-1')
        for k in ('wheelbase_m','control_frequency','max_sensor_skew_sec','speed_window_sec',
                  'max_plausible_speed','max_tracking_error_m','max_heading_error_rad',
                  'max_steering_rate','max_throttle_rate','debug_period','min_map_clearance_m',
                  'overspeed_margin_mps','overspeed_hold_sec','curvature_sample_m',
                  'min_live_body_clearance_m','max_feedback_age_sec','max_feedback_excess',
                  'max_feedback_excess_sec'):
            if c[k] <= 0:
                raise ValueError(f'{k} must be positive')
        for k in ('kp_speed','ki_speed','kd_speed','curvature_gain','lookahead_curve_gain','throttle_feedforward_per_mps'):
            if c[k] < 0:
                raise ValueError(f'{k} cannot be negative')
        if c['speed_history_len']<2 or c['lookahead_curvature_pts']<1 or c['loop_max_trim']<0:
            raise ValueError('Invalid history, curvature or trim length')

    def on_parameters(self, params):
        new = dict(self.cfg)
        for p in params:
            if p.name not in self.live:
                return SetParametersResult(successful=False,reason=f'{p.name} requires restart')
            new[p.name] = p.value
        try:
            self.validate(new)
            if new['enable_motion'] and not self.path_ready:
                raise ValueError('Path invalid')
            if new['enable_motion'] and self.tracking_fault:
                raise ValueError('Tracking fault latched; restart after repositioning')
            if new['enable_motion'] and not self.cfg['enable_motion']:
                if self.status != 'DRY RUN':
                    raise ValueError('Wait for valid DRY RUN before arming')
                if math.dist(self.pos,self.points[0])>0.15 or abs(angle(self.yaw-self.headings[0]))>0.25:
                    raise ValueError('Reposition at start before arming')
        except ValueError as exc:
            return SetParametersResult(successful=False,reason=str(exc))
        if new['enable_motion'] != self.cfg['enable_motion']:
            self.pid.reset(); self.last_pid_sample = None
            self.prev_arc = None; self.lap_progress = 0.0; self.away = False; self.lap_start = None
            self.overspeed_until = -math.inf; self.feedback_excess_since = None
        self.cfg = new
        return SetParametersResult(successful=True)

    def ips_callback(self,msg):
        now = time.monotonic(); pos = np.array([msg.x,msg.y],dtype=float)
        if not np.all(np.isfinite(pos)):
            return
        if self.ips_stamp is not None:
            dt = now-self.ips_stamp
            if dt < 1e-4:
                return
            jump = float(np.linalg.norm(pos-self.pos))
            self.speed_fast = jump / dt
            if jump > max(2.0,1.5*self.cfg['max_plausible_speed']*dt):
                self.history.clear(); self.speed=0.0; self.speed_fast=0.0; self.pid.reset(); self.last_pid_sample=None; self.idx=None
                self.tracking_fault = self.tracking_fault or self.cfg['enable_motion']
                self.get_logger().warn('IPS jump detected; reset/reposition required if armed')
            elif dt > self.cfg['max_tf_age_sec']:
                self.history.clear(); self.speed=0.0; self.speed_fast=0.0; self.pid.reset(); self.last_pid_sample=None
        self.pos = pos; self.ips_stamp = now
        self.history.append((now,pos.copy()))
        while len(self.history)>2 and now-self.history[0][0]>self.cfg['speed_window_sec']:
            self.history.popleft()
        if len(self.history)>1:
            t0,p0=self.history[0]
            measured=clamp(float(np.linalg.norm(pos-p0))/max(now-t0,1e-4),0.0,self.cfg['max_plausible_speed'])
            self.speed=0.5*measured+0.5*self.speed

    def feedback_callback(self,msg):
        value = float(msg.data)
        if math.isfinite(value):
            self.throttle_feedback = value
            self.feedback_stamp = time.monotonic()

    def imu_callback(self,msg):
        try:
            y=yaw_from_quaternion(msg.orientation)
        except ValueError:
            return
        self.yaw=y; self.imu_stamp=time.monotonic()

    def command(self,steer,throttle):
        self.steer=float(steer); self.throttle=float(throttle)
        self.steering_pub.publish(Float32(data=self.steer))
        self.throttle_pub.publish(Float32(data=self.throttle))

    def stop(self,reason):
        self.command(0.0,0.0)
        if self.status != reason:
            self.get_logger().warn(reason)
            self.pid.reset(); self.last_pid_sample=None
            self.idx=None; self.prev_arc=None
        self.status=reason

    def curvature(self,idx):
        n=len(self.points); length=0.0; k=0
        while k<n-1 and length<self.cfg['curvature_sample_m']:
            length+=self.seglen[(idx+k)%n]; k+=1
        j=(idx+k)%n
        return abs(angle(self.headings[j]-self.headings[idx]))/max(float(length),1e-6)

    def curvature_ahead(self,idx,distance):
        maximum=0.0; traveled=0.0; n=len(self.points)
        for k in range(n):
            j=(idx+k)%n; maximum=max(maximum,self.curvature(j))
            traveled+=self.seglen[j]
            if traveled>=distance:
                break
        return maximum

    def nearest(self,pos,yaw):
        """Prefer forward-compatible points; full search after outage."""
        n=len(self.points)
        if self.idx is None:
            ids=np.arange(n)
        else:
            ids=(self.idx+np.arange(-20,41))%n
        def choose(ids):
            dist=np.linalg.norm(self.points[ids]-pos,axis=1)
            head=np.abs(np.arctan2(np.sin(self.headings[ids]-yaw),np.cos(self.headings[ids]-yaw)))
            score=dist+0.12*head
            good=head<=1.5
            if np.any(good):
                score=np.where(good,score,np.inf)
            j=int(np.argmin(score)); return int(ids[j]),float(dist[j])
        i,d=choose(ids)
        if d>self.cfg['max_tracking_error_m'] or (self.idx is not None and i in (ids[0],ids[-1])):
            i,d=choose(np.arange(n))
        self.idx=i
        return i,d

    def lookahead_point(self,idx,distance,pos,yaw):
        n=len(self.points); traveled=0.0
        # Limit forward arc search to avoid jumping across a hairpin or lap.
        limit=max(2.0*distance,0.8)
        last=None
        for step in range(1,n):
            j=(idx+step)%n; traveled+=self.seglen[(j-1)%n]
            v=self.points[j]-pos
            forward=math.cos(yaw)*v[0]+math.sin(yaw)*v[1]
            if forward>0.03:
                last=self.points[j]
                if np.linalg.norm(v)>=distance:
                    return last
            if traveled>=limit:
                break
        return last

    def control(self):
        c=self.cfg; now=time.monotonic()
        dt=1/c['control_frequency'] if self.last_tick is None else clamp(now-self.last_tick,0.001,0.2)
        self.last_tick=now
        if not self.path_ready:
            self.stop('PATH INVALID - no motion'); return
        if self.tracking_fault:
            self.stop('TRACKING FAULT LATCHED - restart after repositioning'); return
        if self.pos is None or self.yaw is None:
            self.stop('WAITING FOR IPS + IMU'); return
        a_ips=now-self.ips_stamp; a_imu=now-self.imu_stamp; age=max(a_ips,a_imu)
        skew=abs(self.ips_stamp-self.imu_stamp)
        if age>c['max_tf_age_sec'] or skew>c['max_sensor_skew_sec']:
            self.tracking_fault=self.tracking_fault or c['enable_motion']
            self.stop('SENSOR STOP: IPS/IMU stale or asynchronous')
            if now-self.last_log>=c['debug_period']:
                self.get_logger().warn(f'ips_age={a_ips:.2f}s imu_age={a_imu:.2f}s skew={skew:.2f}s')
                self.last_log=now
            return
        if len(self.history)<2:
            self.stop('WAITING FOR TWO IPS SAMPLES'); return
        feedback_age=math.inf if self.feedback_stamp is None else now-self.feedback_stamp
        if feedback_age>c['max_feedback_age_sec']:
            self.tracking_fault=self.tracking_fault or c['enable_motion']
            self.stop('SENSOR STOP: throttle feedback missing/stale'); return
        if c['enable_motion'] and self.throttle_feedback>self.throttle+c['max_feedback_excess']:
            if self.feedback_excess_since is None:
                self.feedback_excess_since=now
            elif now-self.feedback_excess_since>c['max_feedback_excess_sec']:
                self.tracking_fault=True
                self.stop(f'ACTUATOR STOP: feedback={self.throttle_feedback:.3f} previous_cmd={self.throttle:.3f}'); return
        else:
            self.feedback_excess_since=None
        body=self.checker.body_minimum(self.pos,self.yaw)
        if body+1e-9<c['min_live_body_clearance_m']:
            self.tracking_fault=self.tracking_fault or c['enable_motion']
            self.stop(f'MAP BODY STOP: approximate clearance={body:.3f}m'); return
        if self.status not in ('ACTIVE','DRY RUN'):
            self.get_logger().info('SENSOR RECOVERED: fresh IPS and IMU')
        p=self.pos.copy(); yaw=self.yaw
        # Predict position and orientation using their own receipt ages.
        if c['latency_compensation'] and c['enable_motion']:
            delta=self.steer*c['max_steering_angle_rad']*c['steering_sign']
            rate=self.speed*math.tan(delta)/c['wheelbase_m']
            t_imu=min(a_imu,c['max_prediction_sec']); t_ips=min(a_ips,c['max_prediction_sec'])
            yaw=angle(yaw+rate*t_imu)
            mid=angle(yaw-0.5*rate*t_ips)
            p+=self.speed*t_ips*np.array([math.cos(mid),math.sin(mid)])
        idx,dist=self.nearest(p,yaw)
        heading=angle(self.headings[idx]-yaw)
        offset=p-self.points[idx]
        cte=-math.sin(self.headings[idx])*offset[0]+math.cos(self.headings[idx])*offset[1]
        if dist>c['max_tracking_error_m'] or abs(heading)>c['max_heading_error_rad']:
            self.tracking_fault=self.tracking_fault or c['enable_motion']
            self.stop(f'TRACKING STOP: idx={idx} distance={dist:.3f}m heading={heading:.2f}rad '
                      f'x={self.pos[0]:.3f} y={self.pos[1]:.3f} yaw={self.yaw:.3f} '
                      f'v_est={self.speed:.2f} v_fast={self.speed_fast:.2f}'); return
        curv=self.curvature_ahead(idx,c['lookahead_curve_window_m'])
        # Keep adaptive lookahead; speed contribution is capped in tight bends.
        ld=max(c['lookahead_floor_m'],c['min_lookahead_m']/(1+c['lookahead_curve_gain']*curv))
        if c['lookahead_curve_gain']==0:
            ld=max(ld,c['lookahead_speed_gain']*self.speed)
        target=self.lookahead_point(idx,ld,p,yaw)
        if target is None:
            self.tracking_fault=self.tracking_fault or c['enable_motion']
            self.stop('TRACKING STOP: no forward lookahead target'); return
        v=target-p; ly=-math.sin(yaw)*v[0]+math.cos(yaw)*v[1]
        actual_ld=max(float(np.linalg.norm(v)),1e-3)
        delta=clamp(math.atan2(2*c['wheelbase_m']*ly,actual_ld**2),-c['max_steering_angle_rad'],c['max_steering_angle_rad'])
        steer_target=c['steering_sign']*delta/c['max_steering_angle_rad']
        braking_curv=self.curvature_ahead(idx,c['speed_lookahead_m'])
        speed_target=clamp(c['base_speed']/(1+c['curvature_gain']*braking_curv),c['min_speed'],c['base_speed'])
        if self.profile is not None:
            speed_target=min(speed_target,float(self.profile[idx]))
        # Latency protection applies whether or not CSV includes a speed column.
        weight=clamp((c['max_tf_age_sec']-age)/(c['max_tf_age_sec']-c['slowdown_start_sec']),0.0,1.0)
        speed_target*=weight
        ff=c['throttle_feedforward_per_mps']*speed_target
        # Latest IPS displacement / receipt interval is a conservative guard,
        # not a calibrated simulator speed. Bursty data can cause false holds.
        speed_guard=max(self.speed,self.speed_fast)
        if speed_guard > speed_target+c['overspeed_margin_mps']:
            self.overspeed_until=now+c['overspeed_hold_sec']
        overspeed=now<self.overspeed_until
        if overspeed:
            self.pid.reset()
            self.last_pid_sample=self.ips_stamp
        if c['enable_motion'] and not overspeed and weight>=1.0 and self.ips_stamp!=self.last_pid_sample:
            sample_dt=dt if self.last_pid_sample is None else clamp(self.ips_stamp-self.last_pid_sample,0.01,1.0)
            self.pid.update(speed_target-speed_guard,sample_dt,c['kp_speed'],c['ki_speed'],c['kd_speed'],ff,c['max_throttle'])
            self.last_pid_sample=self.ips_stamp
        raw=clamp(ff+self.pid.correction,0.0,c['max_throttle'])
        soft_cap=soft_throttle_limit(speed_guard,speed_target,c['overspeed_margin_mps'],c['max_throttle'])
        raw=min(raw,soft_cap)
        if weight<1.0:
            raw=min(raw,ff,self.throttle)
        steer=clamp(steer_target,self.steer-c['max_steering_rate']*dt,self.steer+c['max_steering_rate']*dt)
        throttle=clamp(raw,self.throttle-c['max_throttle_rate']*dt,self.throttle+c['max_throttle_rate']*dt)
        if weight<1.0 or raw<self.throttle:
            throttle=min(throttle,raw)  # reduce throttle immediately
        if overspeed:
            throttle=0.0  # zero throttle, NOT active braking
        if c['enable_motion']:
            self.command(clamp(steer,-1.0,1.0),clamp(throttle,0.0,c['max_throttle']))
            self.status='ACTIVE'
            self.track_lap(idx,now)
        else:
            self.command(0.0,0.0); self.status='DRY RUN'
            self.pid.reset(); self.last_pid_sample=None
        if c['debug_logging'] and now-self.last_log>=c['debug_period']:
            self.get_logger().info(f'{self.status} | idx={idx:3d} e_y={cte:+.3f}m e_head={heading:+.3f}rad '
                f'v_est={self.speed:.2f} v_fast={self.speed_fast:.2f} v_target={speed_target:.2f} curv={braking_curv:.2f} '
                f'overspeed={int(overspeed)} soft_cap={soft_cap:.3f} sensor_weight={weight:.2f} x={self.pos[0]:.3f} y={self.pos[1]:.3f} yaw={self.yaw:.3f} '
                f'Ld={ld:.2f}/{actual_ld:.2f} steer_target={steer_target:+.3f} steer_cmd={self.steer:+.3f} '
                f'thr={self.throttle:.3f} thr_fb={self.throttle_feedback:.3f} fb_age={feedback_age:.2f}s '
                f'body={body:.3f}m ff={ff:.3f} ips_age={a_ips:.2f}s imu_age={a_imu:.2f}s lap={self.lap}')
            self.last_log=now

    def track_lap(self,idx,now):
        if self.lap_start is None:
            if self.speed<0.05:
                return
            self.lap_start=now
        s=float(self.arc[idx]); start_dist=float(np.linalg.norm(self.pos-self.points[0]))
        if self.prev_arc is not None:
            change=(s-self.prev_arc+self.length/2)%self.length-self.length/2
            if abs(change)<2.0:
                self.lap_progress=max(0.0,self.lap_progress+change)
        self.prev_arc=s
        if start_dist>self.cfg['lap_trigger_radius']*self.cfg['lap_exit_radius_factor']:
            self.away=True
        elapsed=now-self.lap_start
        if self.away and start_dist<self.cfg['lap_trigger_radius'] and self.lap_progress>0.85*self.length and elapsed>self.cfg['min_lap_time']:
            self.lap+=1
            self.best_lap=elapsed if self.best_lap is None else min(self.best_lap,elapsed)
            self.last_lap=elapsed
            self.total_lap_time+=elapsed
            self.get_logger().info(f'Lap {self.lap} completed | time={elapsed:.3f}s | best={self.best_lap:.3f}s')
            self.lap_start=now; self.lap_progress=0.0; self.away=False
            self.report_laps()

    def report_laps(self):
        """Session statistics; only the existing validated lap counter contributes."""
        def fmt(value):
            return '-- s' if value is None else f'{value:.3f} s'

        average=self.total_lap_time/self.lap if self.lap else None
        current=(max(0.0,time.monotonic()-self.lap_start)
                 if self.status=='ACTIVE' and self.lap_start is not None else None)
        status=self.status or ('STARTING' if self.path_ready else 'PATH INVALID')
        lines=[
            '========================================',
            '       F1TENTH F2 - RACING REPORT',
            '========================================',
            f'Lap Count        : {self.lap} / 10',
            f'Current Lap Time : {fmt(current)}',
            f'Lap Time (Last)  : {fmt(self.last_lap)}',
            f'Fastest Lap      : {fmt(self.best_lap)}',
            f'Average Time     : {fmt(average)}',
            f'Total Lap Time   : {self.total_lap_time:.3f} s',
            f'Progress         : {min(100,self.lap*10)}%',
            f'Status           : {status}',
            '========================================',
        ]
        self.get_logger().info('\n'+'\n'.join(lines))

    def publish_path(self):
        if not self.path_ready:
            return
        msg=Path(); msg.header.frame_id=self.cfg['map_frame']; msg.header.stamp=self.get_clock().now().to_msg()
        for i in list(range(len(self.points)))+[0]:
            pose=PoseStamped(); pose.header=msg.header
            pose.pose.position.x=float(self.points[i,0]); pose.pose.position.y=float(self.points[i,1])
            yaw=float(self.headings[i]); pose.pose.orientation.z=math.sin(yaw/2); pose.pose.orientation.w=math.cos(yaw/2)
            msg.poses.append(pose)
        self.path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=PIDControllerNode(); rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.command(0.0,0.0)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
