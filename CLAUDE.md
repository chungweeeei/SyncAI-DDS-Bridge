# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`syncai_dds_bridge`: one ROS 2 Humble C++ package, its own repository
(`chungweeeei/SyncAI-DDS-Bridge`), materialised into the robot workspace at
`src/syncai_dds_bridge/` by the workspace's `dependencies.repos` and gitignored
there. The workspace's `CLAUDE.md` (two levels up) holds the stack-wide
conventions — robot_id namespacing, the robot model, the DDS setup per robot,
build-in-container — and applies here. `README.md` is the design, the
parameter table and what is still unverified on a robot; update it in the same
change when a parameter, topic or behaviour moves.

It is the one way a robot's ROS graph (kept on loopback) reaches the other
robots: a whitelist of topics carried between the robot's own DDS domain and a
shared fleet domain (`fleet_domain_id` 42) on one network interface.

## Commands

Builds and tests run inside the robot container, from the workspace root
(`/home/syncrobotic/robot_ws`). Do not build automatically after an edit; the
container is usually a live robot.

```bash
colcon build --packages-select syncai_dds_bridge
colcon test --packages-select syncai_dds_bridge && colcon test-result --verbose
# one test binary
colcon test --packages-select syncai_dds_bridge --ctest-args -R test_links
ros2 launch syncai_dds_bridge dds_bridge.launch.py
```

C++ formatting is `.clang-format` (ROS 2 style, 100 columns); the workspace's
`ruff.toml` lints the launch file.

## Architecture

Three units, split so the tests need no ROS:

- `links.{hpp,cpp}` (`_links` static lib, ROS-free): parses the `links`
  whitelist (`"<local out> <fleet topic> <local in> <type> [best_effort|reliable]"`),
  maps ROS names to DDS names (`ddsTopicName()` → `rt/...`, `ddsTypeName()` →
  `pkg::msg::dds_::Type_`), and generates both domains' CycloneDDS XML
  (`localDomainConfig()`, `fleetDomainConfig()`). `test_links`.
- `opaque_type.{hpp,cpp}` (`_opaque` static lib, CycloneDDS only): a sertype
  whose sample is just the serialized bytes, CDR header included, so any
  message type is carried with no type support loaded. `test_opaque_type`
  runs it on a loopback domain; `fromSer()` from the network is only
  exercised against real ROS endpoints.
- `dds_bridge.{hpp,cpp}` (the `DdsBridge` node): rclcpp for parameters, log
  and timers only, on the robot's domain. The messages go through
  CycloneDDS's C API: one participant per domain, a reader and writer per
  link per direction. `dds_bridge_node.cpp` is `main()` alone: it picks and
  configures the RMW before `rclcpp::init()`.

Constraints an edit can break:

- **Adding a topic is a line in `links`, not code.** Keep it that way.
- **RMW is forced to CycloneDDS** even on the M20 (whose stack is Fast DDS):
  the launch sets `RMW_IMPLEMENTATION` (chosen before `main()`), and the node
  writes `CYCLONEDDS_URI` for the robot's domain before `rclcpp::init()`. On
  Fast DDS the launch passes the stack profile's non-loopback addresses in
  `SYNCAI_DDS_BRIDGE_STACK_ADDRESSES`. The fleet domain's config goes straight
  to `dds_create_domain()` — no generated file.
- **One thread, a waitset over both domains' readers — never a listener.**
  A listener runs on its reader's domain thread, and CycloneDDS aborts
  (`thread_state_awake`) on a write from there to the other domain.
- **A robot never hears itself** — three guards, keep all three: the fleet
  reader has `DDS_IGNORELOCAL_PARTICIPANT`; `parseLinks()` refuses a
  `<local in>` that is any entry's `<local out>`; consumers drop their own
  `robot_id`.
- QoS: fleet side depth 10, each link's own delivery from its optional fifth
  word, `best_effort` (the default) or `reliable` (every robot's bridge must
  agree: a reliable reader matches no best-effort writer); robot side
  best-effort subscription, reliable publisher (matches either kind).
- Empty `interface` = carries nothing (logged once a minute); an interface not
  up yet is retried every 10 s. Multicast is off on both domains, so `peers`
  must list every other robot by address.
- The launch reads `robot_id` from `config/system.ini` (namespace) and lays
  `config/params/<robot_id>/dds_bridge.yaml` over the factory params; an
  unparsable robot file is skipped, never handed to rcl.

## Cross-repository surface

The carried types are `syncai_common`'s `FleetRobotState` (from
`syncai_robot_state`) and `PeerIntent` (from `syncai_global_planner`'s
`Octo3D.peer.*`). Incoming robot states land on the absolute `/robot_state`
— the one exception to the stack's relative topics. Renaming a default link's
topic or type is a change in those repos too. The bridge is not yet in a
session spec (`config/sessions/*.yaml`).
