# Testing Protocol

## Test 1 — 10 consecutive valid laps

1. Start from the defined starting pose.
2. Confirm that only the intended controller publishes drive commands.
3. Reset the lap counter and start the recording.
4. Run until 10 consecutive laps have been completed or the run becomes invalid.
5. A valid run must have no wall collision during the 10-lap sequence.
6. Save controller logs, lap-time CSV, simulator video, and relevant ROS 2 bag data.
7. Record the software commit and all parameters used.

## Test 2 — Fastest valid lap

1. Use the same documented track and simulator configuration.
2. Complete the required 10-lap evaluation run.
3. Exclude laps that violate the official validity rules.
4. Report the fastest valid lap with its run identifier and evidence link.

## ROS 2 bag

Record only the topics required to reproduce and evaluate the experiment. List the actual topics and message types in the accompanying metadata. Verify the bag with `ros2 bag info` after recording.

## Results integrity

Never fill missing measurements with estimates. Keep failed and incomplete runs distinguishable from valid runs.
