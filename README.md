# Robotiq EPick Vacuum Gripper Module

This [Viam module](https://docs.viam.com/) provides a driver for the [Robotiq EPick](https://robotiq.com/products/epick-vacuum-gripper) vacuum gripper connected to a Universal Robots arm.

## Prerequisites

- Robotiq EPick vacuum gripper connected to the UR arm's tool connector
- **Robotiq Grippers URCap installed** on the UR teach pendant (provides the socket server on port 63352)
- The UR controller must be reachable over the network from the machine running viam-server
- Port 63352 must not be blocked by the UR's firewall (see Troubleshooting)

### Installing the Robotiq URCap

1. Download the Robotiq Grippers URCap from [robotiq.com/support](https://robotiq.com/support)
2. Copy the `.urcap` file to a USB drive
3. On the UR teach pendant, switch to **Local** control mode
4. Tap **hamburger menu** (☰) > **Settings** > **System** > **URCaps**
5. Tap **+**, navigate to the USB drive, select the `.urcap` file
6. Restart when prompted
7. After restart: **Installation** > **URCaps** > **Vacuum** > **Dashboard** > **Scan** to detect the EPick
8. Switch back to **Remote** control mode for Viam

### UR Firewall Configuration

The Robotiq URCap socket (port 63352) may be blocked by the UR's security settings. To fix:

1. On the pendant: **Settings** > **Security**
2. Ensure port 63352 is **not** in the "disable inbound access" port range
3. Verify from the viam-server machine: `nc -zv <UR_IP> 63352`

## Configure your EPick gripper

Navigate to the [**CONFIGURE** tab](https://docs.viam.com/configure/) of your machine in the Viam app.

Add the **module** (or search for `robotiq-epick` in the registry):
```json
{
  "type": "registry",
  "name": "viam_robotiq-epick",
  "module_id": "viam:robotiq-epick",
  "version": "latest"
}
```

Add the **gripper component** with a frame parented to the arm. The `translation.z: 196` sets the TCP (tool center point) at the suction cup tips, 196mm from the flange:

```json
{
  "name": "vacuum_gripper",
  "model": "viam:robotiq:epick",
  "type": "gripper",
  "namespace": "rdk",
  "attributes": {
    "host": "10.1.0.84"
  },
  "depends_on": [],
  "frame": {
    "parent": "arm",
    "translation": {
      "x": 0,
      "y": 0,
      "z": 196
    },
    "orientation": {
      "type": "ov_degrees",
      "value": { "x": 0, "y": 0, "z": 1, "th": 0 }
    }
  }
}
```

### Attributes

| Name | Type | Required | Default | Description |
|------|------|----------|---------|-------------|
| `host` | string | **Yes** | - | UR controller IP address |
| `port` | int | No | `63352` | URCap socket port |
| `mode` | string | No | `"automatic"` | Config-level mode hint (Grab always uses advanced mode internally) |
| `max_pressure_pct` | int | No | `60` | Maximum vacuum level (20-100%), when mode is "advanced" |
| `min_pressure_pct` | int | No | `40` | Minimum vacuum level (10-100%), when mode is "advanced" |
| `timeout_ms` | int | No | `3000` | Grip timeout in ms, when mode is "advanced" |
| `include_realsense` | bool | No | `false` | Draw the RealSense camera and bracket. Visualization only — collision geometry is unchanged. |

## Simulated gripper (no hardware)

The `viam:robotiq:simulated-epick-vacuum-gripper` model implements the same
gripper API **without any hardware or network connection** — useful for developing and
testing motion plans and gripper-driven state machines (e.g. a palletizer's vacuum step)
before deploying to a real robot. It reuses the real EPick's kinematic model and collision
geometry, so poses and collision checking behave identically.

Holding behavior is time-driven:

- **`Grab()`** (engage vacuum) — `IsHoldingSomething()` returns `true` after an adjustable
  delay (`grab_delay_ms`), simulating vacuum buildup / object detection latency.
- **`Open()`** (release) — `IsHoldingSomething()` returns `false` immediately.

```json
{
  "name": "vacuum_gripper",
  "model": "viam:robotiq:simulated-epick-vacuum-gripper",
  "type": "gripper",
  "namespace": "rdk",
  "attributes": {
    "grab_delay_ms": 1000
  },
  "frame": {
    "parent": "arm",
    "translation": { "x": 0, "y": 0, "z": 196 },
    "orientation": { "type": "ov_degrees", "value": { "x": 0, "y": 0, "z": 1, "th": 0 } }
  }
}
```

### Simulated attributes

| Name | Type | Required | Default | Description |
|------|------|----------|---------|-------------|
| `grab_delay_ms` | int | No | `1000` | Delay after `Grab()` before `IsHoldingSomething()` reports `true` (≥ 0). Omit or set `0` to use the default of `1000`. |
| `include_realsense` | bool | No | `false` | Draw the RealSense camera and bracket. Visualization only. |

The delay is also adjustable at runtime via `DoCommand`:

```json
{"set_grab_delay_ms": 250}
```

`DoCommand({"get_status": true})` returns the simulated `grabbed`, `holding`, and
`grab_delay_ms` state.

## Frame and Collision Geometry

The frame `translation.z: 196` places the gripper's origin at the **suction cup tips** (196mm from the flange). This is the TCP — the point the motion planner targets when you call `motion.Move`.

The gripper is modeled as six primitives — measured off the CAD, since every solid in it is a clean box or a right circular cylinder. Collision geometry squares the round parts off to their bounding boxes, because the Viam wire protocol has no cylinder type; `Geometries()` draws them round, as meshes. `Kinematics()` returns the collision boxes positioned at **negative Z** from the TCP (back toward the flange):

```
         TCP (Z=0)              <-- gripper frame origin (suction plane)
    ┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄     motion planner targets poses here
                                Z=0 to Z=-26mm: approach gap, no collision
    ┌──┐  ┌──┐  ┌──┐  ┌──┐
    │  │  │  │  │  │  │  │      4 cup cylinders, r 24.5
    │  │  │  │  │  │  │  │      Z=-26 to Z=-70mm (collision)
    └──┘  └──┘  └──┘  └──┘      drawn full length, to Z=-10mm
  ┌──────────────────────────┐
  └──────────────────────────┘  plate box, 204.5 x 126.3 x 3.2mm

         ┌──────────┐
         │          │           body cylinder, 71mm dia
         │          │           collision Z=-70 to Z=-196mm
         └──────────┘           drawn to Z=-199mm
    ━━━━━━━━━━━━━━━━━━━━━━━
    UR Arm Flange (Z=-196)
```

| Part | Shape | Dimensions | Center Z |
|------|-------|-----------|----------|
| Body | box | 71 x 71 x 126 | -133 |
| Mounting plate | box | 204.5 x 126.3 x 3.2 | -68.4 |
| Suction cup (x4) | box | 49 x 49 x 44 | -48 |

The collision model deliberately understates the hardware in two places. `Geometries()` reports both at their true size over `GetGeometries`; note that the app's 3D Scene draws the collision model rather than that render set, so what you see there is the squared-off boxes below.

**The suction cups** are really 60mm long, reaching to Z=-10; the planner sees them at 44mm, stopping at Z=-26. Picking an object up means driving the cups into contact with it, so collision geometry across that gap would make every grab approach register as a collision.

**The body** really reaches Z=-199, 3mm past the flange face, into the space the arm's own end-effector geometry occupies; the planner sees it stop at Z=-196. The model this replaced ended there too, so arm-vs-gripper collision behavior is unchanged.

The RealSense camera is excluded from collision on purpose: the camera component supplies its own geometry through its own frame, and repeating it here would double-count the obstacle. Setting `include_realsense` adds it to the drawing only.

Other modules that attach geometry to this gripper frame (e.g. a held box) place it at the TCP origin — at the cup tips, where the box actually is.

**Dimensions are fitted to the CAD exports** in `epick/meshes/`. Re-derive them with `make fit-primitives` after replacing an export.

## API

Implements the standard [Viam gripper API](https://docs.viam.com/dev/reference/apis/components/gripper/):

| Method | EPick Behavior |
|--------|---------------|
| `Open` | Releases vacuum (opens release valve) |
| `Grab` | Activates vacuum (non-blocking by default, returns immediately) |
| `IsHoldingSomething` | Checks OBJ register + actual pressure for seal detection |
| `Stop` | Stops vacuum regulation |
| `IsMoving` | Returns `true` if an operation is in progress |
| `GetProperties` | Reports `percent_open_supported: false` |
| `SetPercentOpen` | Not implemented; viam-server falls back to `Grab` below 0.5 and `Open` at 0.5 and above (see below) |
| `GetPercentOpen` | Returns `Unimplemented` |

### SetPercentOpen and GetPercentOpen

The EPick does not support percent open, so `GetProperties` reports `percent_open_supported: false` and clients hide the percent open slider. Its vacuum generator is either on or off: the vacuum level is only a regulation threshold that matters once the cups have sealed, so in open air every level short of release behaves the same, and the measured vacuum reads fully open whenever nothing is sealed.

`SetPercentOpen` is not implemented by the module. viam-server maps the call to `Grab` for values below `0.5` and to `Open` for `0.5` and above. `GetPercentOpen` returns `Unimplemented`. To set the holding vacuum, use `max_pressure_pct` and `min_pressure_pct` in advanced mode; the measured pressure is in the `IsHoldingSomething` meta and the `get_status` DoCommand. The simulated model behaves the same way.

### Grab behavior

`Grab()` is **non-blocking by default** — it turns on the vacuum and returns immediately. This is the right workflow for vacuum grippers where the arm still needs to descend onto the workpiece after vacuum is enabled. Use `IsHoldingSomething()` after contact to verify the seal.

Pass `extra["blocking"] = true` for the old behavior (wait up to 5 seconds for object detection).

Internally, `Grab()` always switches to **advanced mode** with **continuous vacuum** (`POS=0`, `SPE=0`) so the pump runs indefinitely until `Open()` is called. This works well with porous materials like cardboard.

The latest command wins: a new `Grab` or `Open` cancels a blocking one in progress, which returns a cancellation error, and `Stop` cancels it and stops regulation. An older call can never cancel a newer one.

### IsHoldingSomething

Checks both the EPick's OBJ register (object detection flags) and actual pressure. In continuous vacuum mode, OBJ may stay at 0 (regulating) even when holding an object, so the pressure fallback (any vacuum >10 kPa) ensures detection works for porous materials.

### DoCommand

**Get full gripper status:**
```json
{"get_status": true}
```
Returns: `object_detected`, `object_status_raw`, `pressure_register`, `pressure_kpa`, `fault_code`, `activation_status`, `mode`.

**Read a raw register:**
```json
{"get": "OBJ"}
```
Available registers: `ACT`, `MOD`, `GTO`, `STA`, `OBJ`, `FLT`, `POS`, `SPE`, `FOR`.

**Write raw registers:**
```json
{"set": {"MOD": "1", "POS": "22", "GTO": "1"}}
```

## Communication Architecture

All socket I/O runs on a **single goroutine** (`ioLoop`). Commands from `Grab()`, `Open()`, `DoCommand()`, etc. are sent via a channel to the I/O goroutine, which sends them on the TCP socket and returns the response. A **keepalive** (`GET ACT`) fires every 500ms on the same goroutine to prevent EPick fault 0x9 (communication timeout after 1 second of silence). The keepalive timer resets after every real command, so it only fires during idle periods.

This lockless design eliminates response interleaving — the keepalive and API commands can never overlap on the socket.

**Auto-reconnect:** if a read or write fails (broken pipe, connection reset, read timeout) — for example because a protective stop or tool-power cycle reset the URCap socket — `ioLoop` transparently re-dials the URCap (with capped 200ms→2s backoff) and retries the command. A reconnect logs `reconnected to EPick URCap`. Without this, a single transient socket drop would take the gripper offline until viam-server restarted, with every subsequent `Grab()` returning `write: broken pipe`.

### Protocol

The Robotiq URCap exposes a TCP socket on port 63352:

```
SET <register> <value>\r\n  ->  "ack"
GET <register>\r\n          ->  "<register> <value>"
```

### EPick register mapping

| Register | SET (output) | GET (input) | Description |
|----------|-------------|-------------|-------------|
| `ACT` | Activate (0/1) | Activation echo | Gripper activation |
| `MOD` | Mode (0=auto, 1=advanced) | Mode echo | Operating mode |
| `GTO` | Regulate (0/1) | Regulate echo | Enable vacuum regulation |
| `POS` | Pressure request (0-255) | Actual pressure | 0=continuous, 1-99=grip, 100+=release |
| `SPE` | Grip timeout (0-255) | - | Each unit = 100ms, 0=no timeout |
| `FOR` | Min pressure (0-255) | - | Minimum vacuum threshold |
| `OBJ` | - | Object status (0-3) | 0=regulating, 1=min, 2=max, 3=none |
| `STA` | - | Activation status | 0=not activated, 3=operational |
| `FLT` | - | Fault code | 0=none, see manual for codes |

## Troubleshooting

### Module connects but times out
Port 63352 may be blocked by the UR's security settings. Check **Settings** > **Security** on the pendant and ensure port 63352 is not in the blocked range.

### "model not registered" error
Ensure both the module AND the gripper component are in the config. The module must be added separately from the component.

### Vacuum doesn't start / fault code 7
The gripper lost activation (ACT=0). This can happen after a protective stop or URCap reset. The module re-asserts ACT=1 on every Grab/Open call, so retrying should work. If it persists, check the pendant for safety faults.

### Vacuum turns off mid-move
Usually caused by the EPick communication timeout (fault 0x9) — the keepalive should prevent this. If it still happens, check network stability to the UR controller. A protective stop also cuts tool power and resets the URCap socket; the module auto-reconnects (look for `reconnected to EPick URCap` in the logs) and the next `Grab()` re-asserts `ACT=1`. Frequent reconnects point to a competing socket client — e.g. a UR program also running Robotiq gripper nodes — since the URCap socket itself accepts multiple clients.

### Weak suction on cardboard
The module uses continuous vacuum mode (POS=0, pump always ON). If suction is still weak, check that all suction cups have good contact and no air leaks around the edges.

## Building

```bash
make build    # Build binary
make module   # Build module archive (bin/module.tar.gz)
make test     # Run tests
make lint     # Run linter
```

## References

- [Robotiq EPick Instruction Manual (e-Series)](https://assets.robotiq.com/website-assets/support_documents/document/EPick_Instruction_Manual_e-Series_PDF_20210709.pdf)
- [Viam Gripper Component Docs](https://docs.viam.com/dev/reference/apis/components/gripper/)
- [viam-modules/robotiq](https://github.com/viam-modules/robotiq) (2F gripper reference implementation)
