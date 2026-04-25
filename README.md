# inspire_rh56e2_hand_ssc_glove_bringup

ROS 2 package providing a combined bringup for the **Inspire RH56E2 dexterous hand** and the **Renesas SSC 7-pad tactile glove** as a single assembly. One `ros2_control_node` manages both hardware components from a single URDF, so all standard ROS 2 tooling sees a unified robot.

## Features
- Single combined URDF (left or right hand) with hand + glove links and `<ros2_control>` blocks
- Single `ros2_control_node` exposing both the hand joint interfaces and the glove pad sensor interfaces
- `joint_state_broadcaster` for the 6 hand joints (with `joint_state_publisher` computing mimic joints)
- `state_interfaces_broadcaster` for all glove pad sensor interfaces
- `position` and `force_threshold` controllers for the hand
- `hand_gripper_action_adapter` exposing a `control_msgs` gripper action / topic
- `foxglove_bridge` (single instance, port 8765) for visualization
- Mock-hardware mode for both devices, no physical devices required

## Related Packages
- `inspire_rh56e2_hand_description`, `inspire_rh56e2_hand_ros2_control` — hand description & hardware interface
- `ssc_tactile_glove_description`, `ssc_tactile_glove_ros2_control` — glove description & hardware interface
- `dexhand_utils` — `hand_gripper_action_adapter` and gripper joint mapping configs

## Package Layout
- `urdf/` — combined URDF xacro files (left + right)
- `config/controller/` — `controller_manager*.yaml` and per-controller YAMLs
- `launch/` — combined bringup launch file

## Prerequisites
- ROS 2 (Jazzy or newer) with `ros2_control` and `ros2_controllers`
- All packages listed in *Related Packages* built and sourced
- For real hardware: serial access to both the hand (default `/dev/ttyUSB0`) and the glove (default `/dev/ttyUSB1`)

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
  glove_serial_port:=/dev/ttyUSB1
```

### Right hand
```bash
ros2 launch inspire_rh56e2_hand_ssc_glove_bringup \
  inspire_rh56e2_hand_ssc_glove.launch.py hand_side:=right
```

Then connect Foxglove Studio to `ws://<host>:8765`.

## Launch Arguments

| Argument | Default | Description |
|---|---|---|
| `use_mock_hardware` | `true` | Use `mock_components/GenericSystem` for both hand and glove |
| `hand_side` | `left` | `left` or `right` |
| `hand_speed` | `1000` | Hand motor speed (0–1000) |
| `hand_baudrate` | `115200` | Hand serial baud rate |
| `hand_serial_port` | `/dev/ttyUSB0` | Hand serial port |
| `glove_serial_port` | `/dev/ttyUSB1` | Glove RIC box serial port |
| `amp_refs_file` | *(empty → `config/amp_refs.default.yaml` shipped with this package)* | YAML with `amp_upper_limit` and `pad_<name>_amp_ref` entries |
| `init_sequence_file` | *(empty → `ssc_tactile_glove_ros2_control/config/ric_box_settings.log`)* | RIC box init log |
| `gripper_mapping` | `rh56e2_gripper_joint_mapping_3finger.yaml` | Gripper-to-joint mapping (resolved from `dexhand_utils/config/`) |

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

## Notes
- The glove URDF is attached to the hand's `base` link with prefix `glove_`, so all glove links/joints are namespaced (`glove_glove_base`, `glove_pad_*`, etc.) while hand links keep their original names.
- `/joint_states` is owned by `joint_state_publisher` (computing mimic joints from `/joint_states_hw`) so Foxglove TF reflects the full hand mesh.
