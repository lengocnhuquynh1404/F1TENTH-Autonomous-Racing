# ROS 2 Bag — F2 recording procedure

This is a lower-load experimental recording profile, not a verified fix for sensor lag. LiDAR best-effort QoS reduces retransmission pressure but may lose samples. Other topic QoS is not overridden.

Connect the simulator and Bridge, start the PID and configure it while stationary. In Terminal 4:

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
source install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1
mkdir -p ~/autodrive_ws/rosbags
cat > ~/autodrive_ws/bag_qos.yaml <<'EOF'
/autodrive/f1tenth_1/lidar:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 5
EOF
nice -n 5 ros2 bag record \
  --no-discovery \
  --max-cache-size 20000000 \
  --qos-profile-overrides-path "$HOME/autodrive_ws/bag_qos.yaml" \
  -o "$HOME/autodrive_ws/rosbags/F2_PID_036_$(date +%Y%m%d_%H%M%S)" \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/steering \
  /autodrive/f1tenth_1/throttle \
  /tf /tf_static
```

All topics must be available before starting with --no-discovery. Verify all five recorder subscriptions before enabling motion. If a topic was not discovered, stop and restart the recorder after the topic exists, or omit --no-discovery. Observe sensor health in DRY RUN for 10–15 s; a short stationary test does not prove stability during a full run.

Stop the vehicle and finalize the recorder with Ctrl+C. Check:

```bash
BAG=$(ls -td ~/autodrive_ws/rosbags/F2_PID_036_* | head -n 1)
ros2 bag info "$BAG"
```

Keep the full directory (metadata.yaml and storage files), verify nonzero counts and expected duration, and link it to the original controller log and video.

## Troubleshooting

- WAITING FOR IPS + IMU: check the simulator-to-Bridge connection.
- SENSOR STOP: preserve logs and stop safely; do not increase the safety timeout to complete a run.
- Fast DDS shared-memory warnings: compare identical runs with/without Bag, inspect actual sensor gaps and resource load. Warnings alone do not establish the cause.
- Diagnose LiDAR impact separately if necessary. A reduced-topic diagnostic bag is not the final five-topic evidence.
- Do not replay against a running live controller or simulator.

No actual bag archive is included yet.
