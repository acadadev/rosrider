# ROSRider Node

ROS 2 driver for the ROSRider control board, over I2C. It takes `cmd_vel` and publishes `/odom`,
`/joint_states` and `/rosrider/diagnostics`. The board parameters of each robot are in `param/`.

### When the motors do not run

The node logs the board's status by name whenever it changes:

| Log | Meaning | What to do |
|-----|---------|------------|
| `BAT_VOLTS_LOW` | Battery below the limit, motors off | Charge or change the battery |
| `BAT_CUTOFF` | Battery empty, the board powers off in 2 s | Charge the battery |
| `INA219_FAULT` | No battery reading for 1 s, motors off | Check the board, then reset it: restarting the node is not enough |
| `INITIAL_UPDATE_ERROR` | A stored parameter was refused at boot, motors off | Correct it in the yaml and restart the node: it writes the value and resets the board |
| `WATCHDOG_RESET` | The board's program had stopped, and it reset itself | It runs again: keep the log |
| `CMD_TIMEOUT` | No speed command | Normal when idle |

All status bits: [rosrider_interfaces](../rosrider_interfaces/README.md).

### Documentation

For complete and comprehensive guides on all aspects of the ROSRider project, please refer to the dedicated documentation site: [https://docs.acada.dev/rosrider_doc](https://docs.acada.dev/rosrider_doc)

---
#### ACADA Robotics ● [https://acada.dev](https://acada.dev)  
[![ACADA Robotics](https://docs.acada.dev/rosrider_doc/images/logo.svg)](https://acada.dev)