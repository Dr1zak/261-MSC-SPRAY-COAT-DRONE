# Spray, landing, and localization simulation

The ROS-controlled X650 mission models a timed spray pulse, returns home, lands on the construction-site pad, and disarms simulated motors. It also consumes a seeded noisy odometry estimate and publishes a small TF tree. The sprayer concept is an **aerosol can depressed by a solenoid**; its Isaac behavior follows the [simulation profile](x650_simulation_profile.md).

## Spray pulse and deposition

`config/spray_model.yaml` holds the provisional flow, solenoid-to-can opening delay, pulse time, nozzle exit speed, cone angle, can volume, wind, and nozzle offset. The neutral `base_link` to `spray_tip` offset comes from the retained payload URDF's joint origins. The mission offsets the body goal so the nominal nozzle sits over the target. `SprayActuatorModel` predicts the ground impact from vehicle pose and velocity, the nozzle offset, a ballistic fall time, and wind. It calculates pulse volume and a cone footprint radius, then reduces the simulated can contents. Repeated `attempt_id` values return the same event without dispensing twice.

The adapter authorizes a pulse using the current approved plan and fresh localized odometry. It checks estimated nozzle alignment, marking altitude, aircraft speed, and battery reserve before sending the command to Isaac. Isaac uses physics state for the ballistic deposition model and moves the imported `can_trigger` joint as a visual proxy for solenoid button depression. The inherited CAD depicts a DS3240 servo. After the modeled pulse and fall, Isaac creates a paint ellipse and measures its centroid in the site frame. `MarkResult` carries the scene centroid, volume, footprint radius, fall time, and authorization evidence. The mission uses actuation acknowledgement to move on and scores placement separately. The spray model excludes droplet drag, rotor downwash, splash, surface wetting, can pressure decay, and propellant depletion. See the [marking accuracy experiment](marking_accuracy.md).

The simulation assumes a 1 A active solenoid in the battery model. `config/x650_spray_hardware.yaml` is an optional physical reference; its unknown coil, stroke, force, and driver fields do not gate the simulation. Manufacturer [solenoid selection guidance](https://www.bicronusa.com/resources/bicron-dc-solenoids-technical-guide/) informed the concept, but no exact solenoid is selected for this virtual aircraft.

## Landing

After the last target, the action returns to a 0.8 m home hover and commands a low landing setpoint. Isaac confirms contact only after the vehicle is below 0.45 m, close to home, nearly level, and nearly stationary for 60 physics steps. It then stops applying rotor forces and reports `/construction/landed`. The action sets `landed: true` only after that acknowledgement. This verifies the *collision-proxy landing behavior* in simulation; it does not qualify skid strength, ground-effect control, a real flight controller's disarm sequence, or physical touchdown loads.

## Localization and TF

`sim-localizer` subscribes to Isaac truth `/construction/odom` and publishes `/construction/localized_odom` with configurable seeded position, velocity, and yaw noise, fixed bias, drift, latency, covariance, and packet dropout intervals. The mission uses this estimate for waypoint arrival, while the deposition model uses Isaac ground-truth pose. The node owns these transforms:

```text
map -> site                   static configurable registration
site -> odom                  static identity
odom -> base_link             dynamic localized estimate
base_link -> spray_tip_nominal static neutral-nozzle offset
```

The neutral tip transform is an approximation while the `nozzle_yaw` joint is unactuated. It is deliberately named `spray_tip_nominal`; it does not claim to track articulated joint motion. Localization comes from Isaac truth plus configured noise, so its errors are controlled simulation inputs. The adapter publishes Isaac physics time on `/clock`; ROS navigation deadlines, odometry, TF and reports use this simulation clock. If the clock stops advancing for ten wall seconds, mission navigation and landing abort rather than wait indefinitely.

## Battery telemetry

`config/x650_battery_model.yaml` defines a 6S, 5.2 Ah open-circuit-voltage curve and 0.09 Ω pack resistance. Isaac integrates estimated motor current, 2 A avionics draw, and 1 A during each solenoid pulse, applies a simple voltage sag calculation, and sends voltage/current/state of charge to the ROS adapter. The adapter publishes `/construction/battery` as `sensor_msgs/BatteryState`. The mission stops starting new marks at 20% modeled charge and attempts to return and land. Rotor thrust remains tied to the fixed 22.2 V proxy curve even as reported pack voltage sags.
