# Tarot LiftDrag torque recording

## Launch in WSL

Run `~/ardupilot_gazebo/tarot_telemetry/prepare.py` before each recording. It prints an independent Gazebo command and an independent ArduPilot/MAVProxy command. In separate terminals, start Gazebo first and then ArduPilot. Use the normal Tarot Octo X defaults and switch CC4 on for HTRQ. Stop both processes after the flight. Preparing another session retries pairing after interrupted runs.

The dedicated run directory is `~/sitl-runs/tarot-liftdrag-telemetry/`. The normal Tarot LiftDrag, fitted Tarot and Iris launchers keep their own files. The telemetry run creates the following recordings.

| File | Contents |
|---|---|
| `logs/NNNNNNNN.BIN` | DataFlash, including GZTM clock anchors and HTRQ during CC4 operation |
| `gz_logs/NNNNNNNN.csv` | Applied rotor moment about complete-model COM and body angular acceleration, both in body FRD, each physics step; compatible with RLS_Live |
| `sessions/<run ID>/blades.csv` | Up to 100 Hz, all 16 blades sampled on the same physics step. Each row records simulation time (µs), rotor and blade indices, wind-relative velocity at the force point (m/s, body FRD), hub minus COM (m, FRD), link-to-FRD quaternion (w,x,y,z), signed shaft speed relative to the body (rad/s) and effective angle of attack (rad). An inactive blade with undefined incidence records NaN. |
| `sessions/<run ID>/models/.../model.sdf`, `fit.json` | Per-blade geometry and aerodynamic settings and per-rotor fit coefficients at session creation |

The body CSV carries the run ID on its first line. It has a pending filename until the BIN's GZTM ID confirms a match. A continuous Gazebo session may span several BINs. Keep the session folder with the body CSV when archiving. To rebuild after changing plugin code, run `cmake -S ~/ardupilot_gazebo/tarot_telemetry -B ~/ardupilot_gazebo/tarot_telemetry/build` and `cmake --build ~/ardupilot_gazebo/tarot_telemetry/build -j2`.

## Compare a flight

Start `~/ardupilot_gazebo/tarot_telemetry/torque_compare.py` and open the flight BIN. Use the Axis selector to display one full-size roll, pitch or yaw plot in body FRD (N·m). Click a curve’s legend label or line sample to hide or show it. Each axis remembers its own selections. Opening the body CSV alone shows the three Gazebo-derived curves over its full session. The BIN additionally provides the actual CC4 estimator trace during controller operation and limits the Gazebo data to the BIN's GZTM coverage.

- **Applied rotor torque** sums the 16 wrenches observed at the physics call, transported to the instantaneous assembly COM. This measures the blades' contribution. Contact, gravity, motor drive and other constraint forces are outside its scope.
- **kf/kq · shaft speed** uses each rotor's simulated signed shaft speed, axial thrust and opposing drag torque. Taking the cross product of the hub lever arm and thrust adds the roll/pitch moment.
- **LiftDrag reconstruction** starts from local air velocity and blade orientation. It calculates the effective angle of attack, in-plane dynamic pressure, sweep, lift, drag and section moment from the saved SDF. It sums each blade force moment about COM and the section moment. Logged applied torque and logged angle of attack are independent checks; neither feeds the reconstruction.
- **CC4 · PWM (HTRQ)** is the existing controller estimate from motor outputs. The viewer converts FLU to FRD and maps the DataFlash clock to simulation time using GZTM. Differences from the shaft-speed fit can include motor dynamics and estimator geometry.

The reconstruction uses simulator access to local blade airflow, azimuth and moving geometry. A deployable estimator would need observations or models for those inputs. Agreement here checks the implemented force calculation; it does not validate the aerodynamic coefficients against real forces.


The body torque tab includes a causal 5 Hz single-pole low-pass of applied moment on the matched simulation timeline. The rotor 0 tab sums the signed LiftDrag lift from both blades on the same simulation step and divides once by the squared relative shaft speed. Samples below 1 rad/s are omitted to avoid an ill-conditioned ratio. The reference is the complete two-blade rotor fit. New recordings include lift_N directly from the solver. Earlier recordings are labeled reconstructed and use the saved airflow, poses and SDF coefficients. In inclined inflow, signed lift and shaft-axis thrust are distinct.
