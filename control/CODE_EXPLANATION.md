# Vehicle control — source code walkthrough

**File:** [pid_controller_node.py](source/pid_controller_node.py). ROS 2 Humble node using adaptive Pure Pursuit, feedforward/PID speed control, sensor and tracking protection, and lap counting. This documents the checked-in development snapshot; the exact installed version for the recorded run still needs confirmation.

### 1. Validate the closed CSV before driving

[Source: lines 131–150](source/pid_controller_node.py#L131-L150)

```python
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
```

load_csv (lines 47–82) reads coordinates, headings and an optional speed profile, rejects invalid data and removes consecutive duplicates. validated_closed_loop requires a repeated start and matching endpoint yaw, removes the duplicate final row internally, checks cyclic spacing, curvature and original-map centre clearance. It does not regenerate a bridge or change the trajectory geometry.

### 2. Discrete PID and anti-windup

[Source: lines 160–178](source/pid_controller_node.py#L160-L178)

```python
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
```

The PID class stores integral, previous error and correction. dt has a lower bound. The candidate integral is clamped to [-1,1]; the derivative is zero on the first sample. Integration is skipped if feedforward plus raw PID would saturate in the same direction as the error. The returned correction is P+I+D, not the final normalized throttle.

### 3. ROS 2 subscriptions and execution

[Source: lines 266–273](source/pid_controller_node.py#L266-L273)

```python
        self.feedback_sub = self.create_subscription(Float32,c['throttle_feedback_topic'],self.feedback_callback,qos)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.control_timer = self.create_timer(1.0/c['control_frequency'],self.control)
        self.path_timer = self.create_timer(1.0,self.publish_path)
        self.get_logger().info('F2 V3.4 + Clean Lap Report ready for dry run. enable_motion=false sends zero commands; check sensor ages before arming.')
        self.report_laps()
        self.lap_report_timer = self.create_timer(2.0,self.report_laps)

```

The node subscribes to IPS Point, IMU and throttle Float32 with best-effort QoS. It installs a parameter callback and timers for control, visualization and the lap report. Publishers for Float32 steering and throttle and nav_msgs/Path are created earlier in __init__. Motion is disabled at startup.

### 4. Validate live parameters and arm safely

[Source: lines 303–327](source/pid_controller_node.py#L303-L327)

```python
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
```

Only fields in self.live may change without restart. New values must pass validation. Enabling requires a valid path, no latched fault, DRY RUN and proximity to the start pose (within 0.15 m and 0.25 rad). Toggling motion resets PID and partial-lap state, not completed-lap statistics.

### 5. Estimate speed from IPS samples

[Source: lines 329–352](source/pid_controller_node.py#L329-L352)

```python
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
```

The latest displacement divided by receipt interval gives speed_fast. Implausible jumps reset history and may latch a fault if armed. Long gaps reset history. The rolling window computes a bounded displacement-rate estimate, then filters it with equal weights for the new and previous estimates. This is not a calibrated direct speed sensor.

### 6. Receive orientation and feedback, publish commands

[Source: lines 354–378](source/pid_controller_node.py#L354-L378)

```python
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
```

feedback_callback records finite throttle feedback and its monotonic receipt time. imu_callback converts quaternion orientation into yaw and records its receipt time. command publishes normalized Float32 outputs; stop publishes zero outputs and resets PID/index state when the status changes.

### 7. Select the nearest point and a forward target

[Source: lines 396–432](source/pid_controller_node.py#L396-L432)

```python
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
```

nearest searches a local cyclic window or the whole route, combining Euclidean distance and heading difference. It prefers heading-compatible points and falls back to full search if needed. lookahead_point follows forward arc length, rejects points behind the car and limits the search to avoid jumping across a hairpin.

### 8. Sensor and actuator protection

[Source: lines 444–466](source/pid_controller_node.py#L444-L466)

```python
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
```

The control callback checks IPS and IMU receipt age and skew, sample count, throttle-feedback age and persistent excess feedback. A fault while armed can latch motion off. Zero commands are sent on a stop. The following code also checks body clearance and later rejects excessive tracking distance or heading error.

### 9. Adaptive Pure Pursuit steering

[Source: lines 491–503](source/pid_controller_node.py#L491-L503)

```python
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
```

curvature_ahead supplies the maximum estimated curvature over a forward window. Requested lookahead is reduced by curvature down to lookahead_floor_m; only zero curve gain activates speed-dependent expansion. The forward target's lateral offset ly and actual distance are used in atan2(2*wheelbase*ly, actual_ld²). The steering angle is clipped and normalized with steering_sign.

### 10. Compute speed target and throttle

[Source: lines 504–529](source/pid_controller_node.py#L504-L529)

```python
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
```

Curvature reduces base_speed, bounded by min_speed and base_speed. An optional CSV speed profile and stale-data weight further lower the target. The guard speed is the larger of filtered and latest IPS estimates. Excess guard speed triggers an overspeed hold and PID reset. With fresh data and motion enabled, PID updates once per new IPS sample. Feedforward plus correction is clipped and tapered by soft_throttle_limit (lines 153–157). Stale data cannot increase throttle.

### 11. Apply rate limits and output

[Source: lines 530–543](source/pid_controller_node.py#L530-L543)

```python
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
```

Steering is slew-rate limited. Throttle rise is limited; reductions may be immediate. Overspeed sets throttle to zero, not active braking. Only enabled motion sends nonzero bounded commands. DRY RUN sends zero commands and resets PID.

### 12. Count laps and measure elapsed time

[Source: lines 552–573](source/pid_controller_node.py#L552-L573)

```python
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
```

The timer starts once estimated speed reaches 0.05. Cyclic arc-length differences accumulate progress, rejecting jumps of 2 m or more. Counting requires departure from the start zone, return within lap_trigger_radius, more than 85% progress and elapsed time above min_lap_time. The callback updates last/best/total times and resets the current-lap state. Counted laps alone do not prove no wall collision.

### 13. Display the racing report

[Source: lines 575–598](source/pid_controller_node.py#L575-L598)

```python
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
```

The report calculates average = total/lap count, shows current time when ACTIVE, and prints count, current/last/fastest/average/total time, progress and status. Progress is capped at 100%. The displayed target of ten is reporting logic, not automatic stopping.

### 14. Visualize and shut down

[Source: lines 600–626](source/pid_controller_node.py#L600-L626)

```python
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


```

publish_path generates a stamped nav_msgs/Path with poses in the configured map frame, including the start again at the end. main initializes ROS, spins the node and in its cleanup attempts to publish zero commands before destroying the node and shutting down ROS, where the context is still active.

## Running the controller

See [the existing four-terminal workflow](../docs/f2_run_workflow.md). No controller source or parameter values were modified by this walkthrough. The actual ROS package, launch file, installed YAML, map and waypoint CSV remain necessary to reproduce the experiment.
