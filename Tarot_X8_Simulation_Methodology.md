# From CAD to Gazebo: the Tarot X8

## Preparing the aircraft in SolidWorks

I started with the Tarot X8 CAD model from Othman Elbaba's thesis at the American University of Beirut (AUB). I edited the assembly until the airframe was symmetric and removed components that were unnecessary for the simulated aircraft. I kept the revised assembly, `Tarot x8 II Gazebo.SLDASM`, alongside its referenced parts and subassemblies in `C:\desktop\Research assisstant\Tarot X8 2`. That folder contains the original component geometry, including the motor mounts, battery mounting, folding arms, landing gear and propellers.

I identified installed components from their CAD names and part numbers, looked up published masses, and corrected the SolidWorks mass properties where I could match the installed part. The motor cable configuration, battery variant and exact propeller model mattered when comparing specifications. For example, I used 25 g for each complete T-Motor P16x5.4 two-blade propeller. I recorded the sources and uncertain matches in `Gazebo_SITL\Tarot_component_mass_register.txt` under the same Windows project root.

## Measuring the body and building the visuals

I defined one aircraft coordinate system in SolidWorks with **X forward, Y left and Z up**. Its origin was on the upper main plate beneath the Pixhawk. I used it to locate all eight motor hubs and the IMU. For the fixed-body report, I suppressed the propellers and measured the remaining assembly as one rigid body. I then measured each propeller design about its hub and took a second report with all eight installed. This gave me both the link properties needed by Gazebo and an independent CAD result for the whole aircraft. The measurements are in `Gazebo_SITL\Tarot_OctaX_measurements.txt`.

I exported six STL files to `C:\desktop\Research assisstant\STL export`. The four stationary meshes share the assembly reference frame and belong to one Gazebo fixed-body link but exported seperately to set visuals for each part independently with one inertia set for all of them as one fixed-body. Each propeller mesh belongs to a rotating link, so the visible blades turn with the simulated shaft. I assigned the colours in the SDF and used the blade colours to identify the two propeller hands during setup. [Gazebo meshes](models/tarot_x8/meshes)

| SolidWorks STL export | Gazebo appearance |
|---|---|
| `battery.STL` | Yellow battery |
| `carbon fiber.STL` | Grey carbon-fibre structure |
| `tarot.STL` | Red Tarot components |
| `rest.STL` | Black remaining hardware |
| `16x5.4 CW prop.STL` | Green clockwise propellers |
| `16x5.4 prop CCW.STL` | Blue counterclockwise propellers |

## Defining the physical model and checking inertia

### Reference frames and SolidWorks configurations

I used the following frames to record centre-of-mass (COM) positions. Each inertia tensor below is taken **about the corresponding COM**, with axes parallel to the listed frame. All tensor entries use the Gazebo/SDF sign convention.

| Item | SolidWorks configuration and component state | Origin and axes |
|---|---|---|
| Fixed body | Assembly `Gazebo_Fixed_Body`, eight propellers suppressed | Assembly `Coordinate System1`, origin on the upper main plate beneath the Pixhawk. X forward, Y left, Z up (FLU). |
| One CW propeller | `16x5.4 prop`, part configuration `Default` | Part `Coordinate System1`, origin at the hub. Local +Z follows the shaft and X/Y lie in the propeller plane. |
| One CCW propeller | `16x5.4 prop CCW`, part configuration `Default` | Same hub and shaft convention, using the mirrored part's own `Coordinate System1`. |
| Complete aircraft | Assembly report labelled `Gazebo_Fixed_Body`, all four CW and four CCW propellers installed | Same upper-plate origin and FLU axes as the fixed body. The complete CAD report uses the installed blade angles. |

### Mass and inertia entered in Gazebo

The values below are the entries used by the SDF. COM coordinates are in **millimetres** from the origin listed above. Every inertia entry is in **kg·m²**. The local propeller X/Y axes coincide with aircraft X/Y at zero joint angle and rotate with the shaft during simulation.

| Property | Fixed body | One CW propeller | One CCW propeller |
|---|---:|---:|---:|
| Mass (kg) | 9.43600775 | 0.025 | 0.025 |
| COM, X / Y / Z (mm) | 2.18771 / −0.58638 / −77.02511 | 0 / 0 / −1.51847 | 0 / 0 / −1.51847 |
| Ixx | 0.96249126 | 0.00000218 | 0.00000218 |
| Iyy | 0.95556277 | 0.00026362 | 0.00026362 |
| Izz | 1.56619907 | 0.00026554 | 0.00026554 |
| Ixy | -0.00038173 | 0.00001377 | -0.00001377 |
| Ixz | -0.00120055 | 0 | 0 |
| Iyz | 0.00018461 | 0 | 0 |

The eight propellers contribute **0.200 kg** to the aircraft. Each sits on a revolute joint at its measured hub location. Its distance from the aircraft COM contributes to the assembled inertia as well as the propeller's own tensor. Two simple boxes on the landing skids define body contact with the ground. [Physical model](models/tarot_x8/model.sdf)

### Complete aircraft in the FLU frame

To check the conversion, I calculated the mass-weighted COM of the nine SDF links. I then used the parallel-axis theorem to shift each link's inertia to that common point and summed the tensors. The table compares the SDF at its initial rotor angles with the complete SolidWorks assembly. Both columns use the aircraft axes and each assembly's own COM. I converted the CAD products of inertia to the SDF sign convention before comparing them.

| Assembly property | SolidWorks CAD | Calculated from SDF |
|---|---:|---:|
| Mass (kg) | 9.63600775 | 9.63600775 |
| COM, X / Y / Z (mm) | 2.15305 / −0.60094 / −74.82941 | 2.08834 / −0.61442 / −74.80050 |
| Ixx (kg m²) | 1.00191661 | 1.00099621 |
| Iyy (kg m²) | 0.99500169 | 0.99541947 |
| Izz (kg m²) | 1.64067760 | 1.64005884 |
| Ixy (kg m²) | −0.00041713 | −0.00046917 |
| Ixz (kg m²) | −0.00117385 | −0.00110668 |
| Iyz (kg m²) | +0.00019910 | +0.00021299 |

The total mass matched exactly. The two centres of mass were **0.072 mm apart**, and the largest relative difference among the three diagonal moments was **0.092%**, on roll.

## Adding propulsion and testing in SITL

I fitted thrust and reaction torque against squared shaft speed using motor–propeller bench data. In Gazebo, ArduPilot's Octo X mixer sends eight individual motor commands. I mapped each output to its rotor joint and assigned the spin direction for the installed propeller. The motor drive follows the requested speed, and the fitted rotor plugin uses the actual joint speed to apply thrust and reaction torque. [Fitted model and motor mapping](models/tarot_x8_fitted/model.sdf) · [Rotor plugin methodology](FittedRotor.md)

I tested the assembled vehicle in the fitted runway world with ArduCopter running in software-in-the-loop (SITL). After checking takeoff and hover, I switched from stock attitude control to the Tarot H-infinity controller (`CC_TYPE=4`), switched back, and landed. In the short hover test with the updated mass properties, reported altitude was **1.99 m** at both controller switches. The flight log confirmed that CC4 produced torque and estimator records while active. [Runway world](worlds/tarot_fitted_runway.sdf) · [Tarot SITL launcher](scripts/tarot-sitl)
