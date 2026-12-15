# ROS 2 Bag

[Recording guide and verification](f2_recording.md) · [Experimental LiDAR QoS](bag_qos.yaml)

The required five-topic recording contains LiDAR, steering feedback, throttle feedback, TF and TF Static. It does not contain IPS, IMU or the steering/throttle command topics. For full controller replay, a separate experiment including the required state and command topics is needed.

**Status:** procedure documented; actual bag directory, metadata, message counts and download link pending. Large bag archives should be shared through an appropriate file hosting mechanism instead of ordinary Git history.
