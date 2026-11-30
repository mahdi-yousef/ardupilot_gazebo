# Tarot blade calibration for Gazebo LiftDrag

The runway world `worlds/tarot_runway.sdf` loads `models/tarot_x8_with_ardupilot/model.sdf`. Each of the eight rotors has two LiftDrag instances, one per blade.

## Where the inputs came from

| Quantity | Value used | Basis |
|---|---:|---|
| Projected area per blade, `area` | 0.004580 m² | Estimated from the CAD-derived STL silhouette using a 20 mm root cut. |
| Effective radius, `cp` | 0.1136 m | Area-weighted RMS radius of that silhouette, chosen to represent the variation of speed squared across the blade. The two force points lie on opposite sides of the shaft. |
| Section chord and pitch | 31.01 mm, 10.86° | Chord from the mesh section at the effective radius. Pitch measured in SolidWorks relative to the rotor disk. |
| Section zero-lift angle | approximately −3.65° | User-read XFLR5 crossing from the refined 0.05° sweep at Re ≈ 98,000. This is a numerical section estimate. |
| Effective incidence, `a0` | 0.253247274464 rad | (10.86° − (−3.65°)) converted to radians. The SDF forward vectors are tangential and lie in the rotor disk. |
| Air density | 1.2041 kg/m³ | Fixed model value. |
| `cla`, `cda` | 3.30697051961, 0.574739667478 per rad | Effective slopes tuned to the whole-propeller static thrust and shaft-torque fits respectively. |

The existing stall and moment settings are retained: `alpha_stall = 1.4` rad, `cla_stall = −0.025`, and `cda_stall = cma = cma_stall = 0`. The static fit samples one pre-stall incidence and provides no stall measurement.

## From blade forces to rotor coefficients

For the static reference condition, the shaft is fixed, the surrounding air is still, and each blade sees tangential speed $V=r|\omega|$. The effective incidence is $a_0$, so $C_L=\mathrm{cla}\,a_0$ and $C_D=|\mathrm{cda}\,a_0|$. Gazebo applies lift along the shaft and drag against the blade's motion. For **one blade**, with $S$ its area and $r$ its force radius,

$$
k_{f,b}=\tfrac12\rho S r^2 C_L,\qquad
k_{t,b}=\tfrac12\rho S r^3 C_D.
$$

The extra radius in the torque term is the drag moment arm about the shaft. With angular speed in rad/s, thrust is $k_f\omega^2$ and the signed aerodynamic shaft torque is $-k_t\omega|\omega|$ about the positive shaft axis. Here $k_t$ is called `kq` in the fitted plugin.

| Contribution | Thrust coefficient, N/(rad/s)² | Torque coefficient, N·m/(rad/s)² |
|---|---:|---:|
| One blade | 2.98009291 × 10⁻⁵ | 5.88367920 × 10⁻⁷ |
| One complete two-blade rotor | 5.96018583 × 10⁻⁵ | 1.17673584 × 10⁻⁶ |

The second row reproduces the existing Tarot fitted-rotor coefficients at the same actual shaft speed. With axial inflow or vehicle motion, LiftDrag recomputes local speed, angle, and force direction. This static calibration therefore establishes neither flight stability nor equality of the two models during maneuvers. CC4's HTRQ torque estimate continues to come from its fitted estimator.

## Run in WSL

Start Gazebo in one terminal:

```bash
gz sim -v 3 -r "$HOME/ardupilot_gazebo/worlds/tarot_runway.sdf"
```

Start ArduPilot and MAVProxy in another:

```bash
~/ardupilot_gazebo/scripts/tarot-liftdrag-sitl
```

The launcher uses the Tarot Octo X and CC4 defaults. Its independent saved parameters live in `~/sitl-runs/tarot-liftdrag/`, and numbered DataFlash recordings are written to its `logs/` subdirectory.
