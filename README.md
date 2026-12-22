# SortBots

![ci](https://github.com/andrearante12/SortBots/actions/workflows/ci.yml/badge.svg)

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

## The robot

<img src="docs/media/demos/robot_full_body.gif" alt="The real robot, full body: picking a box from a table, driving, and unloading it" width="100%">

<sub>The real robot on a package task. Left to right: picking a box from a table, driving to the drop-off, and unloading it. Sped up.</sub>

<img src="docs/media/demos/full_exploration.gif" alt="Real robot exploring an unmapped lab and building a 3D map" width="100%">

<sub>Exploration: the robot drives through an unmapped lab and builds a 3D map with RTAB-Map. Left: camera and depth. Right: the point cloud and the path driven. About 27× speed.</sub>

<img src="docs/media/demos/full_demo_big_map.gif" alt="Real robot running package tasks on the 3D map, beside its camera view" width="100%">

<sub>Package tasks: the robot picks up boxes at A and delivers them to B and C on the 3D map. Left: map and mission steps. Right: robot camera. About 24× speed. [Full-quality video](https://github.com/user-attachments/assets/303753c5-efa7-47e1-81c0-cdf13232c954).</sub>

## Operator dashboard

A warehouse operator can manage multiple robots and assign tasks for avaliable robots to pick up. 

<img src="docs/media/demos/operator_view_demo.gif" alt="Operator dashboard sim view">

## SLAM mapping (RTAB-Map)

Robots are able to operate in an enviornment with no prior knowledge of what the enviornment looks like, by mapping it in real time. 

<img src="docs/media/demos/slam_feature_mapping.gif" alt="RTAB-Map feature matching during SLAM">

## Obstacle detection

Obstacle avoidance test cases in simulation: yield to people and forklifts, stop for step-outs, pass head-on, avoid other robots, and share tracks around blind corners.

<img src="docs/media/demos/obstacle_avoidance_grid.gif" alt="Grid of nine obstacle avoidance test cases in the warehouse simulation, all passing" width="100%">

## Fleet mesh comms

Robots relay messages for each other over a mesh, so a robot out of the gateway's range can still reach it. Shaded circles are each radio's range; the log at the bottom left lists each delivery, its hop count and its latency.

**Both in range.** Both robots are inside the gateway's range, so Robot 1's message to Robot 0 goes through the gateway.

<img src="docs/media/demos/comms_in_range.gif" alt="Comms overlay: both robots in range of the gateway" width="100%">

**2-hop relay.** Robot 1 is out of the gateway's range, so Robot 0 forwards its message.

<img src="docs/media/demos/comms_relay_hop.gif" alt="Comms overlay: a 2-hop relay through the other robot" width="100%">

**Direct vs. routed.** Obstacles block the direct link (red dashes), so the message goes around through Robot 0 (green).

<img src="docs/media/demos/comms_direct_vs_relay.gif" alt="Comms overlay: direct link vs. routed relay around obstacles" width="100%">

## Docs

[Setup](docs/setup.md) · [Running](docs/running.md) · [Architecture](docs/architecture.md) ·
[Testing](docs/testing.md) · [Real robot](docs/real-robot.md) · [Mapping movers](docs/mapping-movers.md) ·
[Manipulation](docs/manipulation.md) · [Arm](docs/arm.md) · [Head camera](docs/head_camera.md) ·
[Magnet](docs/magnet.md) · [Drive](docs/drive.md) · [Comms](docs/commsim.md) ·
[Recording](docs/recording.md) · [Fleet sim](docs/fleetsim.md)

## License

Project code: license to be added. The XLeRobot submodule is Apache 2.0
(`third_party/XLeRobot/LICENSE`).
