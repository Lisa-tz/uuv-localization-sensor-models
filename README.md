# UUV Localization Sensor Models for MATLAB Simulink

Simulink models of the four sensors most commonly used for underwater vehicle localization:

| Sensor | Modeled after | What the model reproduces |
|---|---|---|
| Doppler velocity log (DVL) | Water Linked A50 | per-beam Doppler noise, scale-factor error, bottom detection over terrain, beam loss and loss of bottom lock, altitude-dependent ping rate, measured dropout patterns |
| Ultra-short baseline (USBL) | Cerulean ROVL MK V | noise on time of flight, bearing and elevation (range-dependent, anisotropic position error), travel-time latency, fixed update period, maximum range |
| Depth sensor | Blue Robotics Bar30 | pressure noise, including the increase with thrust |
| IMU | SYD Dynamics TM200 | accelerometer and gyroscope white noise, residual biases, thruster vibration, roll/pitch and integrated heading |

Noise is injected into the raw quantities each sensor measures (travel times, arrival angles, Doppler shifts, pressure), so error structures such as the anisotropic USBL error and partial DVL beam loss follow from the measurement principle. All parameters marked as measured were identified on a BlueROV2 and validated against independent pool recordings; see the paper below.

The models are designed for the open-source, experimentally validated BlueROV2 benchmark of von Benzon et al. [1], but they only need four signals from a vehicle model (see [Inputs](#inputs)), so they can be used with any Simulink vehicle model that provides them.

## Requirements

- MATLAB and Simulink (tested with R2026b); no other toolboxes are needed
- The BlueROV2 benchmark simulator [1], version 1.0.1 or 1.2.0, from https://github.com/ROV-Simulator/ROV-Simulator

In MATLAB R2026b and later, the Virtual Reality blocks of the benchmark (`VR Sink` and two `VR Tracer` blocks) no longer exist and have to be deleted from `ROV_Simulation.slx`, together with the line in its InitFcn callback that sets the world file of `VR Sink`. On Linux and macOS, the Windows-style paths `"Dependencies\Workspaces\..."` in the model callbacks and in `Dependencies/Functions/NoiseSelection.m` have to be replaced, e.g. by `fullfile(fileparts(which("ROV_Simulation.slx")), "Dependencies", "Workspaces", "Sensors.mat")`.

## Installation

1. Install the BlueROV2 benchmark [1].
2. Clone this repository:
   ```
   git clone https://github.com/Lisa-tz/uuv-localization-sensor-models.git
   ```
3. In MATLAB, run `setup_sensors` in the repository folder. It adds the required paths and checks that the benchmark is installed.

## Quick start: sensors on a benchmark run

```matlab
setup_sensors
truth = log_truth('ROV_Simulation');     % run the benchmark and log its true motion
S = run_sensors(truth);                  % simulate all sensors on that motion
plot(S.dvl.t, S.dvl.d(:, 1:3))           % DVL velocity in the DVL frame
```

`log_truth` runs the benchmark model unchanged (signal logging is switched on for this run only) and returns the true motion. `run_sensors` feeds that motion to the sensor models. Because the controller of the benchmark uses the true state, the vehicle motion does not depend on the sensors, so the same motion can be reused for any number of sensor configurations or noise realizations.

To use a different noise realization, set `sim_seed` before calling `run_sensors`:

```matlab
sim_seed = 2;
S2 = run_sensors(truth);
```

## Using the blocks in your own model

1. Open `library/uuv_sensors_lib.slx`, or find it in the Simulink Library Browser.
2. Drag the sensor blocks you need into your model.
3. Connect the block inputs to the vehicle signals listed below.
4. Run `sensor_params` before the simulation, e.g. in the model's InitFcn callback.

### Inputs

All blocks use the notation of Fossen [2]: world frame North-East-Down (NED), body frame forward-right-down (FRD).

| Input | Content | In the benchmark [1] |
|---|---|---|
| `eta` | pose [x y z φ θ ψ]: position in NED (m) and roll, pitch, yaw (rad) | output 1 of `Body2World` |
| `nu` | body velocities [u v w p q r] (m/s, rad/s) | output 1 of `Equation of Motion` |
| `nu_dot` | body accelerations, time derivative of `nu` | output 2 of `Equation of Motion` |
| `tau` | applied thrust [X Y Z K M N] (N, N m) | output 1 of `Thruster Dynamics` |

The main USBL output is what a USBL topside unit measures: slant range, bearing (from the transceiver's x axis, positive towards y) and elevation (positive downwards) of the transponder in the transceiver frame, as reported for example by the ROVL. `usbl_ned` converts this fix to a world position, assuming the transceiver pose is known exactly. Both refer to the transponder, not to the vehicle origin; the transponder is mounted 0.5 m above the origin by default (`usbl_tx_wrt_uuv` in `usbl_params.m`), and the transceiver sits on a surface vessel with pose `usv_pose_w`.

`tau` is used by the IMU and depth sensor for the thrust-dependent noise. The thruster allocation for this is read from the benchmark (`Parameters/TAM.mat`).

### Outputs

Each output is a time series `S.<name>.t`, `S.<name>.d`. Sensors with irregular timing add a counter as the last column, which increases whenever a new measurement is produced; an estimator only has to compare it with its previous value to detect a new measurement.

| Output | Columns of `d` | Rate |
|---|---|---|
| `dvl` | vx vy vz of the DVL in the DVL frame (m/s, NaN when flagged invalid), counter | 3–15 Hz, depends on altitude |
| `dvl_cov` | covariance of the `dvl` velocity in the DVL frame, xx yy zz xy xz yz ((m/s)², NaN when `dvl` is invalid), counter | as `dvl` |
| `dvl_ranges` | slant range of each of the four beams (m) | with each ping |
| `imu` | specific force ax ay az at the IMU position (m/s²) and angular rate ωx ωy ωz (rad/s), in the IMU frame, counter | 17.2 Hz |
| `ahrs_rp` | roll, pitch of the IMU frame (rad), counter | 17.2 Hz |
| `heading` | integrated heading of the IMU frame (rad), counter | 17.2 Hz |
| `usbl` | slant range (m), bearing (rad), elevation (rad) of the transponder in the transceiver frame, counter | 1 Hz, latency = travel time |
| `usbl_ned` | conversion, not a sensor output: the same fix as the transponder position in the world frame, NED (m), counter | as `usbl` |
| `pressure_pa` | absolute pressure (Pa) | 20 Hz |
| `depth_m` | conversion, not a sensor output: depth of the sensor port from the pressure (m) | 20 Hz |

The DVL velocity is the least-squares solution over the beams that hit the seabed (at least three); `dvl_cov` is the beam noise propagated through that solution, so it grows and becomes correlated when a beam is lost.

Like the physical sensors, every output refers to the sensor's own position and axes, set by its mounting pose in `params/` (`dvl_wrt_uuv`, `imu_wrt_uuv`, `depth_wrt_uuv`, `usbl_tx_wrt_uuv`). The DVL velocity therefore includes the velocity ω × r of the DVL's lever arm in turns, and the specific force the tangential and centripetal accelerations of the IMU's lever arm (`imu_wrt_uuv`: 0.16 m forward on our vehicle). An estimator has to account for these poses, as on the real vehicle.

## Parameters

All parameters are set in `params/`: `dvl_params.m`, `usbl_params.m`, `bar30_params.m`, `imu_params.m`, loaded together by `sensor_params.m`. Values are commented with their source (datasheet, measured, assumed); Table II of the paper summarizes them.

Common settings, defined in the workspace before `sensor_params` runs:

| Variable | Effect |
|---|---|
| `sim_seed` | noise realization (default 1) |
| `override_seabed_depth` | mean seabed depth for the DVL (m, default 50) |
| `override_roughness` | seabed roughness (m, default 1) |
| `override_water_density` | water density for the depth sensor (kg/m³, default 997 for fresh water; 1025 for seawater) |

## Limitations

- The USBL update rate and dropouts were measured at short range (0.3–1.9 m) only; the range and angular noise are taken from the manufacturer's specifications, with the range noise checked in water at 1 m.
- Sensor biases were identified from still recordings; the warm-up of the gyroscope bias after power-on is not modeled.
- All parameters were identified in a pool at low speed (up to about 0.3 m/s).


## License


## Acknowledgment

This work was supported by the ABBA project, funded by the Danish Energy Technology Development and Demonstration Programme (EUDP).

## References

[1] M. von Benzon, F. F. Sørensen, E. Uth, J. Jouffroy, J. Liniger, S. Pedersen, "An Open-Source Benchmark Simulator: Control of a BlueROV2 Underwater Robot," *Journal of Marine Science and Engineering*, vol. 10, no. 12, 2022.

[2] T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2nd ed., Wiley, 2021.
