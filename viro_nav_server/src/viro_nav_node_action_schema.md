# viro_nav_node action schema reference

This node is written against a small custom action vocabulary.

## navigate_to_goal
Goal:
- `geometry_msgs/PoseStamped pose`

Feedback:
- `float32 distance_remaining`
- `int32 navigation_status`

Result:
- `bool goal_reached`

## navigate_through_poses
Goal:
- `geometry_msgs/PoseStamped[] poses`

Feedback:
- `int32 current_index`
- `float32 distance_remaining`
- `int32 navigation_status`

Result:
- `bool success`

## spin
Goal:
- `float64 target_angle`
- `float64 angular_speed`

Feedback:
- `float64 rotated_angle`
- `float64 remaining_angle`
- `int32 navigation_status`

Result:
- `bool success`

## backup
Goal:
- `float64 distance`
- `float64 speed`

Feedback:
- `float64 traveled_distance`
- `float64 remaining_distance`
- `int32 navigation_status`

Result:
- `bool success`

## teleop
Goal:
- `float64 duration_sec`
- `float64 linear_speed`
- `float64 angular_speed`

Feedback:
- `string last_command`
- `int32 navigation_status`

Result:
- `bool success`

Teleop commands arrive on the `teleop_command` topic as `std_msgs/String`:
- `forward`
- `backward`
- `left`
- `right`
- `stop`

## waypoint_follower
Goal:
- `geometry_msgs/PoseStamped[] poses`
- `float64 dwell_time_sec`

Feedback:
- `int32 current_index`
- `float32 distance_remaining`
- `int32 navigation_status`

Result:
- `bool success`

## Notes

The node is designed so that:
- the planner service provides a path
- the controller service provides a twist
- the action servers only coordinate the behavior

That is why the code is reusable and easy to teach.
