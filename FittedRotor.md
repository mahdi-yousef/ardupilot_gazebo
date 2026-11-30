# Tarot fitted rotor plugin

The fitted Tarot uses measured shaft speed to calculate the thrust and aerodynamic drag torque of each propeller. The editable implementation is [FittedRotor.cc](FittedRotor.cc). Its compiled form, `build/libTarotFittedRotor.so`, is a Linux **shared object**. Like a DLL on Windows, it contains machine code that another program can load. Gazebo loads this library inside its simulation server.

## Follow one motor from PWM to force

1. ArduCopter's Octo X mixer produces eight motor outputs. In MAVProxy, `rc 3` changes the pilot's throttle input. Use `watch SERVO_OUTPUT_RAW` to inspect the individual motor PWM outputs.
2. The Gazebo ArduPilot plugin receives the output array. Its SDF entry for channel 0 maps motor 1 to `tarot_x8::rotor_0_joint`. With the current settings, the commanded joint speed in rad/s is the signed multiplier times `clamp((PWM − 1100) / 800, 0, 1)`. The multiplier is −838 for CW and +838 for CCW. An output of 1500 µs on motor 1 requests −419 rad/s. A pilot input of `rc 3 1500` alone does not specify any individual motor output.
3. The ArduPilot plugin's velocity controller applies joint torque to approach that speed. Rotor inertia, damping and aerodynamic load affect the actual speed. This controller represents the simulated motor drive and is separate from ArduCopter's flight controller.
4. Each fitted rotor instance reads its joint's **actual signed angular velocity** and applies a force and torque to its rotating link. Gazebo integrates the motion of the aircraft.

The motor controller configuration and the eight fitted rotor entries are in [the fitted model](models/tarot_x8_fitted/model.sdf). The rotor links, joints, inertia and propeller meshes are in [the physical model](models/tarot_x8/model.sdf). The [fitted runway world](worlds/tarot_fitted_runway.sdf) includes the fitted model.

## What happens at each physics step

In the source, `Configure()` runs once when an instance loads. It resolves the joint and link names, reads the two fitted coefficients, and requests the joint velocity component. The registration macro at the end of the file exposes the class and its two callback interfaces to Gazebo. [Gazebo system plugin lifecycle](https://gazebosim.org/api/sim/8/createsystemplugins.html)

`PreUpdate()` returns early when the simulation is paused, the joint handle is null, or the joint velocity component has no sample. With a sample available it executes this block from [FittedRotor.cc](FittedRotor.cc):

```cpp
const double omega = velocity->Data()[0];
if (omega == 0.0)
  return;
const double speedSquared = omega * omega;
const auto axis = gz::sim::worldPose(link, ecm).Rot().RotateVector(
    gz::math::Vector3d::UnitZ);
// Each Tarot rotor link is centered on its shaft. Apply air torque
// only once; the driven joint transmits reaction to the airframe.
gz::sim::Link(link).AddWorldWrench(ecm,
    axis * (thrustCoefficient * speedSquared),
    axis * (-torqueCoefficient * omega * std::abs(omega)));
```

The joint supplies the actual signed shaft speed `omega` in rad/s. Thrust along rotor +Z is `kf * omega²` for either direction. Drag torque about that axis is `−kq * omega * |omega|`, so it opposes the measured spin even when a motor mapping commands the wrong direction. At zero speed the plugin applies no wrench. The rotor’s local +Z follows the aircraft as it tilts.

The bench coefficients describe normal rotation. Reusing their magnitudes for reverse rotation is an assumption for simulating mapping errors. A fixed-pitch blade spinning backward may produce different loads in a physical test.

| Propeller hand | Actual shaft speed (rad/s) | Thrust along +Z (N) | Torque about +Z (N·m) |
|---|---:|---:|---:|
| CW | -400 | +9.536 | +0.1883 |
| CCW | +400 | +9.536 | -0.1883 |
| CW | +400 | +9.536 | -0.1883 |
| CCW | -400 | +9.536 | +0.1883 |

## Configure a rotor in SDF

The first rotor entry is:

```xml
<plugin filename="TarotFittedRotor" name="tarot::FittedRotor">
  <joint_name>tarot_x8::rotor_0_joint</joint_name>
  <link_name>tarot_x8::rotor_0</link_name>
  <kf>5.9601858287536123e-5</kf>
  <kq>1.1767358397523584e-6</kq>
</plugin>
```

| Field | Meaning |
|---|---|
| `filename` | Library Gazebo resolves to `libTarotFittedRotor.so` in its system plugin search path. |
| `name` | Registered C++ class inside the library. Eight entries create eight instances of that class. |
| `joint_name` | Scoped name of the revolute joint providing angular velocity. |
| `link_name` | Scoped name of the rotor link receiving the wrench. Its local +Z is the thrust axis. |
| `kf` | Thrust coefficient in N/(rad/s)². |
| `kq` | Aerodynamic drag torque coefficient in N·m/(rad/s)². |

| Direction | ArduPilot motors | Gazebo rotor suffixes |
|---|---|---|
| CW | 1, 2, 7, 8 | 0, 1, 6, 7 |
| CCW | 3, 4, 5, 6 | 2, 3, 4, 5 |

## Calibrate or change the model

The installed coefficients come from the single-propeller U7 and P16×5.4 bench test with the AT 55A ESC. For each row, convert RPM to `ω = RPM × 2π / 60`, thrust from kgf to N by multiplying by 9.80665, and express torque magnitude in N·m. Set `x = ω²`. The least-squares fits through zero are `kf = Σ(xT) / Σ(x²)` and `kq = Σ(xQ) / Σ(x²)`. [Bench measurements](https://database.tytorobotics.com/tests/r7q4/t-motor-u7-490kv-with-t-motor-p16x54)

| Desired change | Where to make it | How it takes effect |
|---|---|---|
| Update the measured coefficients | Edit `kf` and `kq` in each applicable fitted rotor entry. | Restart Gazebo. |
| Change the PWM range or speed multiplier | Edit the ArduPilot `<control>` entries in the fitted model. | Restart Gazebo. |
| Use a nonlinear bench PWM-to-RPM table | Implement interpolation in the motor command path upstream of the joint velocity controller. The current mapping is linear. | Rebuild the component implementing the mapping and restart. |
| Change the force or drag equation | Edit `FittedRotor.cc`. | Rebuild the shared library and restart Gazebo. |
| Change rotor inertia or appearance | Edit the physical Tarot model. | Restart Gazebo. |

This is a static propeller fit. Shaft speed and orientation determine its aerodynamic output. Blade pitch, forward-flight inflow, battery voltage and ESC dynamics have no separate terms in these equations. Keep one source of aerodynamic thrust per rotor to avoid double-counting forces.

## Build and inspect in Ubuntu WSL

Run these commands from the repository root. The direct build uses the installed C++ compiler, `pkg-config`, and the Gazebo Sim 8 and gz-plugin 2 development packages. Stop the fitted simulation before rebuilding its installed library.

```bash
cd ~/ardupilot_gazebo
pkg-config --modversion gz-sim8 gz-plugin2
mkdir -p build
g++ -std=c++17 -O2 -fPIC -shared FittedRotor.cc \
  -o build/libTarotFittedRotor.so \
  $(pkg-config --cflags --libs gz-sim8 gz-plugin2)

gz plugin --info --plugin "$PWD/build/libTarotFittedRotor.so"
```

`-shared` builds the loadable library, `-fPIC` produces position-independent code, and `pkg-config` supplies Gazebo's include and link flags. The inspection output should list **tarot::FittedRotor**, **ISystemConfigure**, and **ISystemPreUpdate**. This plugin currently uses the direct build above; the repository's main CMake configuration has no fitted rotor target.

## Run and diagnose

Open two Ubuntu terminals. This installation already sets `GZ_SIM_SYSTEM_PLUGIN_PATH` and `GZ_SIM_RESOURCE_PATH` in `~/.bashrc`.

**Terminal 1 — Gazebo**

```bash
gz sim -v 3 -r "$HOME/ardupilot_gazebo/worlds/tarot_fitted_runway.sdf"
```

**Terminal 2 — ArduCopter**

```bash
~/ardupilot_gazebo/scripts/tarot-sitl
```

| Symptom | Check |
|---|---|
| Gazebo cannot find the library | Run the inspection command above. Check that `echo "$GZ_SIM_SYSTEM_PLUGIN_PATH"` includes `$HOME/ardupilot_gazebo/build` expanded to its absolute path. |
| Gazebo reports “requires one matching rotor link and joint” | Compare both scoped names in the fitted model with the included physical model. Each must resolve to exactly one entity. |
| Rotor does not spin | Check the corresponding ArduPilot motor output, channel mapping and velocity controller. The fitted rotor reads motion supplied by that joint. |
| Unexpected yaw torque | Inspect the signed joint speed and the ArduPilot channel-to-joint mapping. The air torque reverses when the shaft reverses. |
| Thrust differs from the bench value | Compare actual joint RPM at the same motor PWM first, then evaluate the force fit at that actual RPM. |
