# SortBots

![ci](https://github.com/andrearante12/SortBots/actions/workflows/ci.yml/badge.svg)

<img src="docs/media/demos/full_demo_big_map.gif" alt="Full demo: the robot runs its package tasks on the 3D map, beside its camera view" width="100%">

<sub>Full demo: the 3D map with waypoints and mission steps (left) and the robot camera (right). The GIF plays at 2× the speed shown. [Full-quality video](https://github.com/user-attachments/assets/303753c5-efa7-47e1-81c0-cdf13232c954).</sub>

Fully autonomous mobile robots performing collaborative
indoor logistics, built on
[XLeRobot](https://github.com/Vector-Wangel/XLeRobot).

Unlike commercial AMR
systems that rely on extensive per-facility infrastructure,
SortBots targets the opposite operating point: rapid deployment
in unmapped environments, with collaboration as the primary
mechanism for both efficiency and resilience. Robots divide work via decentralized task allocation,
coordinate passage through shared spaces, and dynamically
re-allocate tasks when one is blocked or delayed. Applications to autonomous delivery logistics in dynamic enviornemnts, such as warehouses, shelf restocking, or serving foods in restaurants.

## Warehouse Logistics

<img src="docs/media/demos/pick_and_place.gif" alt="Real robot pick and place" width="220" align="right">

Using a magnetic end effector, the robot picks up a package from a pick location, loads it into its storage basket, then brings it to the dropoff location.

<br clear="right">

## Operator dashboard

A warehouse operator can manage multiple robots and assign tasks for avaliable robots to pick up. 

<img src="docs/media/demos/operator_view_demo.gif" alt="Operator dashboard sim view">

## SLAM mapping (RTAB-Map)

Robots are able to operate in an enviornment with no prior knowledge of what the enviornment looks like, by mapping it in real time. 

<img src="docs/media/demos/slam_feature_mapping.gif" alt="RTAB-Map feature matching during SLAM">

## Obstacle detection

Robots use a combination of vision and depth based algorithms in order to identify and avoid dynamic obstacles

| Pedestrian | Another robot |
|---|---|
| ![Detect-pedestrian test case](docs/media/demos/detect_pedestrian.gif) | ![Detect-other-robot test case](docs/media/demos/detect_robot.gif) |

Obstacle avoidance test cases in simulation: yield to people and forklifts, stop for step-outs, pass head-on, avoid other robots, and share tracks around blind corners.

<img src="docs/media/demos/obstacle_avoidance_grid.gif" alt="Grid of nine obstacle avoidance test cases in the warehouse simulation, all passing" width="100%">

## Fleet mesh comms

| Both in range | 2-hop relay | Direct vs. routed |
|---|---|---|
| ![Comms overlay: both robots in range of the gateway](docs/media/demos/comms_in_range.gif) | ![Comms overlay: a 2-hop relay through the other robot](docs/media/demos/comms_relay_hop.gif) | ![Comms overlay: direct link vs. routed relay around obstacles](docs/media/demos/comms_direct_vs_relay.gif) |

## Docs

[Setup](docs/setup.md) · [Running](docs/running.md) · [Architecture](docs/architecture.md) ·
[Testing](docs/testing.md) · [Real robot](docs/real-robot.md) · [Mapping movers](docs/mapping-movers.md) ·
[Manipulation](docs/manipulation.md) · [Arm](docs/arm.md) · [Head camera](docs/head_camera.md) ·
[Magnet](docs/magnet.md) · [Drive](docs/drive.md) · [Comms](docs/commsim.md) ·
[Recording](docs/recording.md) · [Fleet sim](docs/fleetsim.md)

## License

Project code: license to be added. The XLeRobot submodule is Apache 2.0
(`third_party/XLeRobot/LICENSE`).
