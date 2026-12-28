"""Measured facts about the robot and the track, in metres. Not tuning values: those are in
config/settings.yaml. x is ahead of the wheel axle, y is to the left of the robot's centre line."""

LANE_WIDTH_M = 0.65          # normal lane; the zigzag is 0.50, the gate straight 0.40

# Robot outline seen from the wheel axle (the robot is 279 x 220.5 mm).
FRONT_M, REAR_M, HALF_WIDTH_M = 0.100, -0.179, 0.110
WHEEL_HALF_M = 0.11          # outer side of the wheels from the centre line

# Camera: position ahead of the axle, and distance ahead of the camera = CAMERA_DEPTH_K / (row - horizon).
# Fitted on the lidar distance to the blocks in run_20261225_152319, frames 124-130 (spread about 5%).
# The horizon row is measured by the robot itself at the start. Re-fit both if the camera is moved.
CAMERA_X_M = 0.065
CAMERA_Z_M = 0.103           # height above the ground
CAMERA_DEPTH_K = 24.8
