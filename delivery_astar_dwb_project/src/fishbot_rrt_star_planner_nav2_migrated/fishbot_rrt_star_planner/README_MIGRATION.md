# fishbot_rrt_star_planner

This package is a ROS2/Nav2 migration practice package based on the ROS1 repository `rafaelbarretorb/rrt_star_global_planner`.

## What was migrated

ROS1 original:
- `nav_core::BaseGlobalPlanner`
- `makePlan(start, goal, std::vector<geometry_msgs::PoseStamped>& plan)`
- `costmap_2d::Costmap2D`
- `ros::NodeHandle` parameters
- `ROS_INFO / ROS_WARN`
- `rrt_star_planner_plugin.xml` exported to `nav_core`

ROS2/Nav2 migrated version:
- `nav2_core::GlobalPlanner`
- `createPlan(start, goal) -> nav_msgs::msg::Path`
- `nav2_costmap_2d::Costmap2D`
- lifecycle node parameter declaration and reading
- `RCLCPP_INFO / RCLCPP_WARN`
- pluginlib XML exported to `nav2_core`

## Use in your Nav2 parameter file

Replace your planner plugin with:

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0
    use_sim_time: true
    planner_plugins:
      - GridBased

    GridBased:
      plugin: "fishbot_rrt_star_planner/RRTStarPlanner"
      goal_tolerance: 0.50
      radius: 1.00
      epsilon: 0.25
      max_num_nodes: 5000
      min_num_nodes: 300
      goal_sample_rate: 0.08
      obstacle_cost_threshold: 253
      allow_unknown: false
      sampling_padding: 0.10
```

## Notes

RRT* is a sampling planner. It can be slower and more random than A*/Smac planners on 2D grid maps. Use it for migration practice and algorithm comparison, not as the first production choice for a low-speed delivery robot.
