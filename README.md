# R2B4

R2B4 is a Raspberry Pi differential-drive research robot. It combines a native
V3 controller, ROS 2 mapping/navigation, a local cognitive executive (LCE), Python
skills and optional language/vision model interaction.

[Magyar áttekintés](README.hu.md) · [Documentation map](docs/README.md)

The repository contains a working research system, not evidence of reliable
unattended autonomy. Source and active configuration describe what is wired;
tests, replay and dated physical measurements establish different, limited facts.
This documentation was checked against the working tree on **25 November 2026**.

## System at a glance

| Area | Current implementation | Read next |
| --- | --- | --- |
| Physical control | Closed-input L0–L12 pipeline, nominal 50 Hz, one final motor/safety path; encoder, BNO055 and RPLIDAR process edges; RP1 PWM | [V3 runtime](docs/V3_RUNTIME.md) |
| Mapping/navigation | Isolated ROS 2 Jazzy SLAM Toolbox and Nav2; currently SmacPlanner2D + WheelAwareMPPIController; Room Cruise uses frontier proposals and known-space coverage | [ROS components](docs/ROS2_COMPONENTS.md) |
| Local cognition | PublicRobotRuntime, BrainCore goals/task graphs, behaviors, semantic/spatial memory and supervised Python workers | [LCE and agent](docs/PUBLIC_ROBOT_SYSTEM.md) |
| Skills/SDK | Saved Python modules, common async SDK, observer/media sessions and motor-free learning trials | [SDK](docs/ROBOT_SDK_AND_SKILLS.md), [skill library](robot_skills/README.md) |
| Perception/interaction | Independent demand-driven camera/detector owner, media, voice and optional model providers/ER2 | [Perception and voice](docs/PERCEPTION_AND_VOICE.md) |
| Development evidence | MCAP flight recorder, explicit EVI compiler, DIAG, native replay, virtual-device ROS simulator and focused test gates | [Tools](docs/TOOLS.md), [tests](docs/PYTEST_POLICY.md) |

Human/agent/skill requests reach V3 through the common RobotInterface and canonical
CommandGateway. ROS navigation returns timestamped guidance; L12 retains the final
motor decision. Detailed authority remains in the [layer contract](STRUKTURALIS_RETEGEK_V3.md)
and [async runtime contract](ASZINKRON_RUNTIME_CONTRACT_V3.md).

## Start here

On an already configured host, inspect the source-derived command catalog:

```bash
./r help
./r commands --json
./r test
```

A clone alone does not install ROS environments, camera packages, models, hardware
configuration or credentials. See [configuration and setup](docs/CONFIGURATION.md)
and the [launcher guide](docs/R_LAUNCHER.md) before operating a robot. Physical motion
requires explicit authorization for the current task and the canonical safety path.

The [documentation map](docs/README.md) separates current implementation, existing
contracts, evidence limits and historical reports. [AGENTS.md](AGENTS.md) is the
short development entry point; runtime files, captures and backups are not current
system documentation.
