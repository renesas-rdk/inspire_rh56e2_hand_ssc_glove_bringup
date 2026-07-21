# inspire_rh56e2_hand_ssc_glove_bringup

ROS 2 package providing a combined bringup for the **Inspire RH56E2 dexterous hand** and the **Renesas SSC 7-pad tactile glove** as a single assembly. One `ros2_control_node` manages both hardware components from a single URDF, so all standard ROS 2 tooling sees a unified robot.

## Features
- Single combined URDF (left or right hand) with hand + glove links and `<ros2_control>` blocks
- Single `ros2_control_node` exposing both the hand joint interfaces and the glove pad sensor interfaces
- `joint_state_broadcaster` for the 6 hand joints (with `joint_state_publisher` computing mimic joints)
- `state_interfaces_broadcaster` for all glove pad sensor interfaces
- `position` and `force_threshold` controllers for the hand
- `hand_gripper_action_adapter` exposing a `control_msgs` gripper action / topic
- `foxglove_bridge` direct node (single instance, port 8765 by default) for visualization
- Mock-hardware mode for both devices, no physical devices required
- Fake tactile glove broadcaster (auto-enabled in mock mode) for driving the
  per-pad contact visualization in Foxglove without real sensor hardware

## Related Packages
- `inspire_rh56e2_hand_description`, `inspire_rh56e2_hand_ros2_control` — hand description & hardware interface
- `ssc_tactile_glove_description`, `ssc_tactile_glove_ros2_control` — glove description & hardware interface
- `dexhand_utils` — `hand_gripper_action_adapter` and gripper joint mapping configs

## Package Layout
- `urdf/` — combined URDF xacro files (left + right)
- `config/controller/` — `controller_manager*.yaml` and per-controller YAMLs
- `config/foxglove/` — Foxglove Studio layout(s) with the tactile-pad visibility user script
- `launch/` — combined bringup launch file
- `scripts/` — `fake_tactile_glove_broadcaster.py` (used in mock mode)

## Prerequisites
- ROS 2 (Jazzy or newer) with `ros2_control` and `ros2_controllers`
- All packages listed in *Related Packages* built and sourced
- For real hardware: serial access to both the hand (default `/dev/ttyUSB0`) and the glove (default `/dev/ttyACM0`)

## Launch

### Mock hardware (no devices required)
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py use_mock_hardware:=true
```

### Real hardware
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py \
  use_mock_hardware:=false \
  hand_serial_port:=/dev/ttyUSB0 \
  glove_serial_port:=/dev/ttyACM0
```

### Mixed: real hand + mock glove
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py \
  hand_use_mock_hardware:=false \
  glove_use_mock_hardware:=true \
  hand_serial_port:=/dev/ttyUSB0
```

### Mixed: mock hand + real glove
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py \
  hand_use_mock_hardware:=true \
  glove_use_mock_hardware:=false \
  glove_serial_port:=/dev/ttyACM0
```

### Right hand
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py hand_side:=right
```

Then connect Foxglove Studio to `ws://<host>:8765`. Pass
`run_foxglove_bridge_on_target:=false` when an external PC runs the bridge.

## Launch Arguments

| Argument | Default | Description |
|---|---|---|
| `use_mock_hardware` | `true` | Shared default for both hand and glove. Auto-applies to whichever of `hand_use_mock_hardware` / `glove_use_mock_hardware` is left unset. |
| `hand_use_mock_hardware` | *(empty → falls back to `use_mock_hardware`)* | Use `mock_components/GenericSystem` for the hand only. |
| `glove_use_mock_hardware` | *(empty → falls back to `use_mock_hardware`)* | Use `mock_components/GenericSystem` for the glove only. When true the real `tactile_glove_state_broadcaster` is replaced by `fake_tactile_glove_broadcaster.py` (see [Mock-mode tactile contact](#mock-mode-tactile-contact)). |
| `hand_side` | `left` | `left` or `right` |
| `hand_speed` | `1000` | Hand motor speed (0–1000) |
| `hand_baudrate` | `115200` | Hand serial baud rate |
| `hand_serial_port` | `/dev/ttyUSB0` | Hand serial port |
| `glove_serial_port` | `/dev/ttyACM0` | Glove RIC box serial port |
| `glove_calibration_file` | *(empty → shipped glove calibration file, `config/amp_refs.default.yaml`)* | YAML with `amp_upper_limit` and `pad_<name>_amp_ref` entries |
| `init_sequence_file` | *(empty → `ssc_tactile_glove_ros2_control/config/ric_box_settings.log`)* | RIC box init log |
| `gripper_mapping` | `rh56e2_gripper_joint_mapping.yaml` | Multi-profile gripper-to-joint mapping (resolved from `dexhand_utils/config/`); switch profile at runtime via `set_grasp_profile` |
| `run_foxglove_bridge_on_target` | `true` | Start `foxglove_bridge` on this target; set `false` when running the bridge externally |
| `foxglove_bridge_port` | `8765` | WebSocket port used by the target bridge |
| `foxglove_best_effort_qos_topic_whitelist` | `[".*image_raw.*"]` | Regex list for Foxglove BEST_EFFORT subscriptions |

## Controllers

| Controller | Type | Purpose |
|---|---|---|
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | Publishes the 6 hand joint states |
| `inspire_rh56e2_hand_joint_position_controller` | `position_controllers/JointGroupPositionController` | Per-joint position commands |
| `inspire_rh56e2_hand_force_threshold_controller` | `forward_command_controller/ForwardCommandController` | Per-finger force thresholds (grams) |
| `tactile_glove_state_broadcaster` | `state_interfaces_broadcaster/StateInterfacesBroadcaster` | Publishes 24 glove pad sensor interfaces (6 pads × {contact, amplitude, i, q}) |

## Manual Test Commands

Direct hand position command:
```bash
ros2 topic pub -1 /inspire_rh56e2_hand_joint_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1.6, 0.6, 0.0, 0.0, 1.4, 1.4]}"
```

Gripper command interface:
```bash
ros2 topic pub -1 /gripper_command control_msgs/msg/GripperCommand \
  "{position: 0.03, max_effort: 10.0}"

ros2 action send_goal /gripper_cmd control_msgs/action/ParallelGripperCommand \
  "{command: {position: [0.025], effort: [10.0]}}"
```

Per-finger force thresholds:
```bash
ros2 topic pub -1 /inspire_rh56e2_hand_force_threshold_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1000, 1000, 1000, 1000, 1000, 1000]}"
```

Inspect glove sensor stream:
```bash
ros2 topic echo /tactile_glove_state_broadcaster/values
```

## Mock-mode tactile contact

In mock mode the ros2_control `mock_components/GenericSystem` only emits zeros
on the glove sensor interfaces, so the per-pad contact bits never assert and
the Foxglove visualization stays dark. To allow visualization and integration
tests without a real glove, the launch file replaces the real
`tactile_glove_state_broadcaster` with `scripts/fake_tactile_glove_broadcaster.py`
whenever `use_mock_hardware:=true`.

The fake node mirrors the real broadcaster topic shape 1:1:

- `/tactile_glove_state_broadcaster/names` — `control_msgs/Keys`, transient-local
- `/tactile_glove_state_broadcaster/values` — `control_msgs/Float64Values`, ~50 Hz

Drive contact bits via:

- Topic: `/fake_tactile_glove_contact`
- Type: `std_msgs/Float64MultiArray`
- `data` order: `[thumb, index, middle, ring, pinky, palm]` (any value > 0.5 → contact)

Example — assert thumb and middle contact:
```bash
ros2 topic pub -1 /fake_tactile_glove_contact std_msgs/msg/Float64MultiArray \
  "{data: [1, 0, 1, 0, 0, 0]}"
```

The `amplitude`, `i`, and `q` interfaces remain zero — only `contact` is
controllable from the command topic.

### Foxglove tactile-pad visibility overlay

`config/foxglove/hand_w_tactile_glove.json` ships a Foxglove user script
(`toggle_tictile_area`) that subscribes to the broadcaster `names`/`values`
topics and emits a `foxglove.SceneUpdate` on `/foxglove/tactile_pad_visibility`.
When any pad's `glove_pad_<part>/contact` interface goes above `0.5`, a thin
cube is drawn on the corresponding sensor link (`palm_force_sensor`,
`thumb_force_sensor_3`, `index_force_sensor_2`, …). Subscribe the 3D panel to
`/foxglove/tactile_pad_visibility` to see the overlay.

## Foxglove layouts and extension

`config/foxglove/` ships three layouts and the companion extension `.foxe`:

| File | Purpose |
|---|---|
| `hand_w_tactile_glove_ui_ext.json` | **Recommended.** Uses the custom Hand Console + Tactile Pads panels from the extension below. |
| `hand_w_tactile_glove_ui.json` | Plain UI layout (built-in panels only). |
| `hand_w_tactile_glove_dbg.json` | Debug layout with raw topic / RawMessages views. |
| `renesasuxsst.foxglove-dexhand-panels-1.0.0.foxe` | Companion Foxglove extension. Source: [`foxglove_inspire_hand_panels/`](../../../../../foxglove_inspire_hand_panels/). |

### One-time: install the extension

1. Open Foxglove Studio (Desktop).
2. *Settings → Extensions → Install from file…*
3. Pick `config/foxglove/renesasuxsst.foxglove-dexhand-panels-1.0.0.foxe`.
4. Restart Foxglove Studio (or reload the panel registry).

The extension registers two panels (*Dexterous Hand Console*, *Dexterous Hand Tactile Pads*) and two message converters that turn `/dynamic_joint_states` and the tactile broadcaster's `names`/`values` pair into name-keyed topics `/inspire_hand/joints` and `/tactile_glove/pads` (used by the plot panels in the layout).

### Per-session: load the layout

1. Launch the bringup (see [Launch](#launch)). It auto-starts `foxglove_bridge` on port 8765.
2. In Foxglove Studio, *Open connection… → Foxglove WebSocket → `ws://<host>:8765`*.
3. *Layout → Import from file… → `config/foxglove/hand_w_tactile_glove_ui_ext.json`*.

You should now see the Hand Console + Tactile Pads on the left, the URDF in the 3D panel, and the Joint Position / Joint Force / Tactile Pad Amplitude tabs on the right.

### Display recommendation (Dark theme)

For the clearest contrast in the custom Hand Console and Tactile Pads panels,
use Foxglove in **Dark** appearance mode:

1. Open *Settings* in Foxglove Studio.
2. Go to *Appearance*.
3. Set Theme to **Dark** (or **Follow System** if your OS is already in dark mode).

The extension panels auto-follow Foxglove theme settings (Dark/Light/Follow System),
but the dark palette is recommended for best visual readability during operation.

## Notes
- The glove URDF is attached to the hand's `base` link with prefix `glove_`, so all glove links/joints are namespaced (`glove_glove_base`, `glove_pad_*`, etc.) while hand links keep their original names.
- `/joint_states` is owned by `joint_state_publisher` (computing mimic joints from `/joint_states_hw`) so Foxglove TF reflects the full hand mesh.
