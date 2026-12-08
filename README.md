<!-- Banner: generated with tools/make_integration_banner.py from https://github.com/AutoAPMS/auto-apms, run from this repository root:
python3 <auto-apms>/tools/make_integration_banner.py \
  --title 'Nav2 Navigators' --subtitle 'AutoAPMS behaviors inside the Nav2 BT Navigator' \
  --chip NavigateToPose --chip 'Any behavior' --chip 'Nav2 BT nodes' \
  --icon https://raw.githubusercontent.com/ros-navigation/navigation2/main/doc/nav2_logo.png -o docs/banner.svg
-->
<p align="center"><img src="docs/banner.svg" alt="AutoAPMS Nav2 Navigators: AutoAPMS behaviors inside the Nav2 BT Navigator" width="100%"></p>

<p align="center">
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/jazzy.yaml"><img alt="Jazzy (apt)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/jazzy.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/kilted.yaml"><img alt="Kilted (apt)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/kilted.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/lyrical.yaml"><img alt="Lyrical (apt)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/lyrical.yaml/badge.svg"></a>
  <br>
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/jazzy-source.yaml"><img alt="Jazzy (source)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/jazzy-source.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/kilted-source.yaml"><img alt="Kilted (source)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/kilted-source.yaml/badge.svg"></a>
  <a href="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/lyrical-source.yaml"><img alt="Lyrical (source)" src="https://github.com/AutoAPMS/auto_apms_nav2/actions/workflows/lyrical-source.yaml/badge.svg"></a>
</p>

This package plugs [AutoAPMS](https://github.com/AutoAPMS/auto-apms) into [Nav2](https://nav2.org/). It provides navigator plugins for the Nav2 BT Navigator that run behavior trees with the AutoAPMS executor, so Nav2 trees and your own behaviors share one execution engine, one CLI and one way of registering nodes.

The full documentation, including a walkthrough in the TurtleBot3 simulation, is in the [Nav2 integration guide](https://autoapms.github.io/auto-apms-guide/integration/nav2).

## How it fits together

```mermaid
flowchart LR
  client["Action client<br>(RViz, ros2 behavior, ...)"] --> nav["Nav2 BT Navigator"]
  nav --> plugin["AutoAPMS navigator plugin"]
  plugin --> exec["AutoAPMS executor"]
  exec --> nodes["Nav2 BT nodes<br>(registered via node manifest)"]
  nodes --> servers["Nav2 servers<br>(planner, controller, behaviors)"]
```

## What's inside

| Component | What it does |
| :--- | :--- |
| **`NavigateToPoseNavigator`** | Serves Nav2's `navigate_to_pose` action. Each goal runs Nav2's default *navigate to pose with replanning and recovery* tree in an AutoAPMS executor. |
| **`GenericBehaviorNavigator`** | Runs any AutoAPMS behavior through the `StartTreeExecutor` action, with all executor features: build handlers, behavior library, parameters, Groot2 monitoring. |
| **Nav2 BT nodes** | All Nav2 behavior tree nodes, registered under the node manifest `auto_apms_nav2::behavior_tree_nodes`. |
| **Nav2 trees** | Every tree shipped with `nav2_bt_navigator`, registered as a behavior, e.g. `auto_apms_nav2::navigate_to_pose_w_replanning_and_recovery::MainTree`. |

Both navigators put the entries Nav2 nodes expect (`node`, `tf_buffer`, timeouts, ...) on the blackboard of the tree and all its subtrees. They also take part in Nav2's navigator muxer, so only one navigator runs at a time.

## Usage

Add the navigators to the `bt_navigator` parameters (see [config/bt_navigator_params.yaml](config/bt_navigator_params.yaml)):

```yaml
bt_navigator:
  ros__parameters:
    navigators: ['auto_apms_navigate_to_pose', 'auto_apms_generic_behavior']
    auto_apms_navigate_to_pose:
      plugin: "auto_apms_nav2::NavigateToPoseNavigator"
    auto_apms_generic_behavior:
      plugin: "auto_apms_nav2::GenericBehaviorNavigator"
```

Try it in the TurtleBot3 simulation (needs `nav2_bringup` and `nav2_minimal_tb3_sim`):

```bash
ros2 launch auto_apms_nav2 tb3_simulation_w_generic_bt_navigator_launch.py
```

Set the initial pose, then navigate as usual through `navigate_to_pose`, or run any behavior on the generic navigator:

```bash
ros2 behavior list | grep auto_apms_nav2
ros2 behavior run --start-action /auto_apms_generic_behavior_navigator/start \
  --build-handler auto_apms_behavior_tree::TreeFromStringBuildHandler \
  --node-manifest auto_apms_nav2::behavior_tree_nodes \
  --build-request '
<root BTCPP_format="4" main_tree_to_execute="SpinAndWait">
  <BehaviorTree ID="SpinAndWait">
    <Sequence>
      <Spin spin_dist="1.57"/>
      <Wait wait_duration="1.0"/>
    </Sequence>
  </BehaviorTree>
</root>'
```

## Supported distributions

Jazzy, Kilted and Lyrical. Rolling is not covered because Nav2 has no Rolling release.

- **apt** workflows build against the released AutoAPMS packages.
- **source** workflows build against AutoAPMS `master` to catch incompatibilities before a release.

## License

Apache-2.0, see [LICENSE](LICENSE).
