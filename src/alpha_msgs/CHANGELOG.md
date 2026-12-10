# Alpha Msgs

Custom ROS2 msgs for alpha drone

___
# Version 0.1.0
- Added note on standard of using quaternion wxyz for all msg
___
## 0.1.1
Changes for DA1
- Added `SpatialObservation.msg` for 2 spatial observation box.
- Remove contact sensing and hazard_distance from `FusePerception.msg`

## 0.1.2
- `FusePerception.msg` now use strictly ENU and FLU frame, with both world and body frame info.
