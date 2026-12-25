# syncai_dds_bridge

A whitelist bridge between a robot's own DDS domain and the fleet's. Every
SyncAI robot keeps its ROS graph on loopback (`config/cyclonedds.xml`, the
M20's Fast DDS profile), so nothing a robot publishes leaves it. This node is
the one way out: it carries the topics its whitelist names to a second DDS
domain the robots share over one network interface, and the other robots'
copies of those topics back in.

It carries two things (`syncai_global_planner`'s README, "Peers"): each
robot's state (`syncai_common/FleetRobotState`, from `syncai_robot_state`),
so the others know where it is and how it is, and while it has a route where
it is going (`syncai_common/PeerIntent`, from the planner), so the others
plan beside it.

**Status: run as three containers on one machine (2026-12-16), not yet on a
robot or over Wi-Fi.** The whitelist and the DDS configuration are covered by
`test/test_links.cpp`, the opaque type by `test/test_opaque_type.cpp`. "To verify on the robot" below lists what held there
and what is still assumed.

## Design

One process, two DDS participants:

| | Domain | Interface | Who else is on it |
|---|---|---|---|
| robot side | the robot's own (`ROS_DOMAIN_ID`: 1 on a G23, 0 on an M20) | loopback | the robot's stack |
| fleet side | `fleet_domain_id` (42) | `interface` | every other robot's bridge, by address (`peers`) |

A link `"<local out> <fleet topic> <local in> <type> [best_effort|reliable]"`
is carried both ways:

```
robot01                            fleet domain                    robot02
/robot01/fleet/robot_state ──────▶ /robot_state       ──────▶ /robot_state
/robot_state               ◀────── /robot_state       ◀────── /robot02/fleet/robot_state
/robot01/peer/intent       ──────▶ /fleet/peer_intent ──────▶ /robot02/peer/heard
/robot01/peer/heard        ◀────── /fleet/peer_intent ◀────── /robot02/peer/intent
```

On a robot `/robot_state` is the **other** robots' states only — an absolute
name, the one exception to the stack's relative topics; its own is
`/<robot_id>/robot_state` (the backend's `RobotState`) and
`/<robot_id>/fleet/robot_state` (what is sent).

The messages are carried on **CycloneDDS's own C API**, not through rclcpp:
one participant on each domain, readers and writers of an opaque type
(`opaque_type.hpp`) that is only the serialized bytes, CDR header included —
built as `rmw_cyclonedds` builds its own. So a new topic is a line in
`links`, not code, and no type support is loaded. Every topic and type has
the name ROS gives it on DDS (`rt/robot01/peer/heard`,
`syncai_common::msg::dds_::PeerIntent_`, `ddsTopicName()` / `ddsTypeName()`), so what
the bridge writes is an ordinary ROS topic to `ros2 topic echo` (its
publisher shows as `_CREATED_BY_BARE_DDS_APP_`). rclcpp remains for the
parameters, the log and the timers; its node is on the robot's domain only.

One thread carries both ways: a waitset takes the readers of both domains.
Not a listener — a listener runs on a thread of its reader's domain, and
CycloneDDS aborts (`thread_state_awake` assertion) on a write from there to
the other domain's writer.

**A robot's own messages only go out.** Three things keep a message from
coming back to the robot that sent it, or from going round for ever:

1. The fleet-side reader ignores this participant's own writers
   (`DDS_IGNORELOCAL_PARTICIPANT`), so what the bridge sends to
   `/fleet/peer_intent` it does not read back.
2. What comes in is published on a *different* local topic from the one that
   goes out, and the whitelist is refused at startup when any entry's
   `<local in>` is some entry's `<local out>` (`parseLinks()`).
3. The reader drops what carries its own `robot_id` (the planner does; a new
   link's reader should).

**CycloneDDS on every robot**, whatever the stack runs on (the M20's is Fast
DDS): the fleet's domain is then one DDS implementation, and CycloneDDS takes
one configuration per domain and names an interface by name. The launch sets
`RMW_IMPLEMENTATION` (rmw picks it before `main()`); the node writes the
robot's domain's configuration into `CYCLONEDDS_URI` before `rclcpp::init()`,
whose rmw makes that domain and the bridge's participant joins it, and hands
the fleet's to `dds_create_domain()` directly — no generated file, and it
cannot be started on the stack's own DDS config by mistake. Both domains are unicast
only, multicast off.

**QoS.** A link's last word is its delivery on the fleet's domain, depth 10
either way. `best_effort`, and a link without the word: a lost message is the
next one's to replace, and the reader is expected to cope (the planner
forgets a robot it has not heard for 3 s). `reliable`: a lost message is sent
again while it is among the sender's last 10, for a message the next one does
not replace (a request, a reply). **The same on every robot**: a reliable
reader matches no best effort writer, so a robot whose link is reliable hears
none whose link is not, and the status line reads "no other robot heard". On the robot's side the
subscription is always best effort (it matches a reliable writer too) and the
publisher reliable (it matches a reader of either kind).

**No interface, no exit.** With `interface` empty the bridge carries nothing
and says so once a minute. With an interface that is not up (Wi-Fi still
connecting, a robot on the bench) the fleet's domain cannot be created; the
bridge logs why and tries again every 10 s.

## Parameters

`params/dds_bridge_params.yaml` (`/**/dds_bridge`), then the robot's own file,
`config/params/<robot_id>/dds_bridge.yaml` in the workspace (gitignored
there, written by hand on the robot), a later one winning key by key. All are
read at startup.

| Parameter | Default | Notes |
|---|---|---|
| `fleet_domain_id` | `42` | The domain the robots share; the same on every robot, and not a robot's own (refused) |
| `interface` | `""` | The network interface of the fleet's domain (`ip -br addr`; the M20's Wi-Fi is `wlP1p1s0`). Empty = nothing is carried |
| `peers` | `""` | The other robots' addresses, separated by spaces or commas. Multicast is off: list every other robot on every robot. Use addresses — a name that does not resolve keeps the fleet's domain from opening |
| `links` | the planners' intents | The whitelist, one entry a line (above). The fleet topic is absolute; local names are relative to the robot's namespace; an optional fifth word, `best_effort` (the default) or `reliable`, is the link's delivery between the robots ("QoS") |

A robot's file:

```yaml
/**/dds_bridge:
  ros__parameters:
    interface: "wlP1p1s0"
    peers: "192.168.1.12 192.168.1.13"
```

## Running

Not in a session spec yet. In the robot container, beside the nav session:

```bash
ros2 launch syncai_dds_bridge dds_bridge.launch.py
```

The log says what it is wired to at startup, each link, and once a minute
how many messages went each way — with the likely reason when a direction is
silent.

To look at the fleet's domain from a shell on a robot:

```bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=42 \
CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><General><AllowMulticast>false</AllowMulticast><Interfaces><NetworkInterface name="wlP1p1s0"/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address="192.168.1.12"/><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>' \
ros2 topic echo --no-daemon /fleet/peer_intent syncai_common/msg/PeerIntent
```

## To verify on the robot

Nothing has run on a robot or over Wi-Fi. Items 1, 2, 3 and the first half of
5 held on 2026-12-16 as three containers on one machine, each robot's graph
in its own network namespace and a docker network as the fleet's (every
bridge heard 60 of 60 intents a minute from each of the other two); items 4
and 6 have not been run at all. In this order:

1. **It builds** (`colcon build --packages-select syncai_dds_bridge`) and
   `colcon test` passes `test_links`.
2. **Two domains in one process.** The startup line "fleet domain 42 is up"
   appears; `ros2 topic list` on the robot shows no `/fleet/...` topic and no
   other robot's, and on the fleet's domain `/robot_state` and
   `/fleet/peer_intent` alone. `ss -ulpn` cannot show it:
   CycloneDDS binds every receive port to `0.0.0.0`, the robot's own stack's
   too, and what keeps a domain on its interface is the addresses it
   announces and the peers it is told.
3. **A robot does not hear itself**: with one robot alone,
   `ros2 topic echo /<robot_id>/peer/heard` stays silent while
   `/<robot_id>/peer/intent` is published (`DDS_IGNORELOCAL_PARTICIPANT`).
4. **On an M20, the bridge (CycloneDDS) and the stack (Fast DDS) find each
   other on loopback**: the status line counts messages "sent". If it stays
   at 0 with the planner publishing, they do not, and the bridge has to run
   on Fast DDS on that robot instead.
5. **Two robots**: each one's `peer/heard` carries the other's intent; stop
   one bridge and the other's status line reads "no other robot heard".
6. **The retry**: start with the interface down, bring it up, and the fleet's
   domain opens within 10 s.

## Limits

- Anyone on the same network segment with the domain id can publish on a
  fleet topic. Nothing is authenticated.
- `peers` is a fixed list read at startup: a robot that changes address, or a
  new robot, is an edit on every robot and a restart of each bridge.
- A link is always carried both ways; there is no out-only or in-only entry.
- Delivery is all of a link's QoS that can be set: depth 10 and volatile
  are fixed, so a latched (transient local) topic is carried without its
  latch. A reliable link has not been run between two robots.
- An interface that changes address while the bridge runs (a DHCP renewal
  onto another one) is not followed; restart the bridge.

## Tests

```bash
colcon test --packages-select syncai_dds_bridge && colcon test-result --verbose
```

`test_links` is ROS-free: the whitelist's parsing, the refusal of a link that
would send back what it heard, the names on DDS, and what reaches each
domain's configuration. `test_opaque_type` writes and takes bytes on a
loopback domain of its own; the path from the network (`fromSer()`) is only
exercised against real ROS endpoints (two containers, `ros2 topic pub` on one
and `ros2 topic echo` on the other's `peer/heard` and on the fleet's domain,
2026-12-16 — the native bridge's first run).
