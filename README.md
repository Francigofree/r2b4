# R2B4

R2B4 is a general-purpose cognitive autonomous mobile robot and an experimental robotics research platform. It combines autonomous navigation, multimodal environmental perception, persistent spatial and semantic memory, human–robot interaction, and local cognitive decision-making.

The project aims to develop an agentic mobile robot capable of autonomous activity selection, proactive behavior, adaptive task planning, and self-monitoring.

The system lies at the intersection of cognitive robotics, autonomous mobile robotics, and Embodied AI.

[Magyar áttekintés](README.hu.md) · [Documentation map](docs/README.md) ·
[HOME roadmap and next-session entry point (Hungarian)](docs/HOME_KEPESSEGEK.md)

**As of 28 December 2026, the next development direction is HOME / `home_life`.**
[GOLDEN / HYPERACTIVE LIFE is functionally closed with human acceptance](docs/AGENTIKUS_KEPESSEGEK.md).
Its integrated local autonomy, perception, planning and communication form the
baseline. The former full K01–K15 measurement verdict remains NOT PROVEN.
HOME develops concrete household activities using the existing Brain, World,
TaskGraph, SDK and skill owners. The first `home_life` H0/H1 slice is implemented; physical acceptance and H2–H5 remain open.
Accepted RC/FP, the shortened physical M1 demonstration and the M2/M3 functional
acceptance on 23 December remain the baseline within their evidence limits.
Structural and infrastructure work must serve a concrete HOME function or a demonstrated
functional/safety issue; earlier programs are preserved background.

The repository contains a working research system, not evidence of reliable
unattended autonomy. Source and active configuration describe what is wired;
tests, replay and dated physical measurements establish different, limited facts.
Pico and localization wiring was checked on **9 December 2026**.

## System at a glance

| Area | Current implementation | Read next |
| --- | --- | --- |
| Physical control | Nominal 50 Hz Motion Core through V3 ingress; one FinalSafetyGate permits Pico 2 W wheel targets; local encoder/FF/PI/PWM and lease on the MCU | [Motion Core](docs/MOTION_CORE.md), [runtime](docs/V3_RUNTIME.md) |
| Localization/navigation | ROS 2 Jazzy robot_localization EKF, SLAM Toolbox and Nav2 Smac/RPP; Room Cruise frontier and coverage goals | [ROS components](docs/ROS2_COMPONENTS.md) |
| Local cognition | PublicRobotRuntime, BrainCore goals/task graphs, behaviors, semantic/spatial memory and supervised Python workers | [LCE and agent](docs/PUBLIC_ROBOT_SYSTEM.md) |
| Skills/SDK | Saved Python modules, common async SDK, observer/media sessions and motor-free learning trials | [SDK](docs/ROBOT_SDK_AND_SKILLS.md), [skill library](robot_skills/README.md) |
| Perception/interaction | Independent demand-driven camera/detector owner, media, voice and optional model providers/ER2 | [Perception and voice](docs/PERCEPTION_AND_VOICE.md) |
| Development evidence | MCAP flight recorder, direct MCAP reader, DIAG, native replay, virtual-device ROS simulator and focused test gates | [Tools](docs/TOOLS.md), [tests](docs/PYTEST_POLICY.md) |

Human/agent/skill requests reach V3 through the common RobotInterface and canonical
CommandGateway. ROS navigation returns timestamped guidance; L12 retains the final
host motor decision; Pico enforces its local limits. The [robot constitution](ROBOT_ALKOTMANY.md)
governs ownership, execution, safety and validation. The [decentralization results](docs/DECENTRALIZACIO.md)
remain available as background.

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
