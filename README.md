# L1Quad Motor Degradation for PX4 v1.17.0

This project extends the L1 adaptive geometric controller port with
configurable Motor 1 thrust degradation for Gazebo Harmonic SITL.

The existing L1 failure flight modes are retained. While either mode is
active, `L1_MOT1_SCALE` controls the remaining Motor 1 thrust:

- `1.0`: full thrust
- `0.8`: 80% remaining thrust (default)
- `0.0`: complete Motor 1 failure

Outside the failure modes, or while disarmed, Motor 1 automatically returns to
100%. Yaw control remains enabled.

## Current Status

Development and testing are performed on the `sitl` branch with PX4 v1.17.0
and the Gazebo `x500` model. At the default 80% setting, the vehicle has been
verified to hold position and yaw with approximately 0–1 cm altitude error
during sustained hover.

## Repository Layout

```text
./l1_adaptive_control/     L1 controller and parameters
./l1_keyboard_throttle/    optional SITL keyboard input
./patches/                 PX4 v1.17.0 integration patches
./scripts/install_sitl.sh  SITL installer
./指导.txt                  Chinese operating guide
```

This repository contains the controller and integration files, not a complete
PX4 source tree.

## Quick Start

```sh
git clone --recurse-submodules \
  https://github.com/Edwin-Shao/L1Quad-Motor-Degradation.git \
  ./L1Quad-Motor-Degradation
cd ./L1Quad-Motor-Degradation
git switch sitl
git submodule update --init --recursive

./scripts/install_sitl.sh ./PX4-Autopilot
make -C ./PX4-Autopilot px4_sitl gz_x500
```

At the `pxh>` prompt, take off normally and enter the degradation mode:

```text
param set L1_MOT1_SCALE 0.8
commander arm -f
commander takeoff
commander mode l1_failure
```

Wait for a stable normal hover before entering the failure mode. Manual
stopping of `mc_rate_control` is not required.

See [指导.txt](指导.txt) for joystick setup, mode switching, verification, and
troubleshooting.

## References

- [Original L1Quad project](https://github.com/sigma-pi/L1Quad)
- [PX4 Autopilot](https://github.com/PX4/PX4-Autopilot)
