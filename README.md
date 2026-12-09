# Adaptive Cruise Control (ACC) Simulation

A Python-based Adaptive Cruise Control simulation designed to investigate vehicle following, multi-lane traffic interactions, sensor uncertainty, lane-changing decisions, and collision avoidance.

The project combines longitudinal vehicle control, radar-based perception, Kalman filtering, sensor fusion, fail-safe behavior, and multi-vehicle traffic simulation in a modular environment.

<p align="center">
  <img src="results/acc_animation.gif" alt="Integrated three-lane ACC simulation with live traffic, lane changes, and safety dashboard" width="850">
</p>
<p align="center">
  <b>Python · Pygame · NumPy · Matplotlib · Kalman Filtering · Sensor Fusion</b>
</p>

## Simulation Overview

The animated preview above is captured directly from the integrated Pygame simulation (`src/realtime_simulation.py`), including its three-lane traffic, live dashboard, autonomous lane changes, and emergency-response behavior. Regenerate it with `python -m src.generate_integrated_animation`.

The simulation models an ego vehicle driving in a three-lane road environment surrounded by dynamically moving traffic vehicles.

The ACC system continuously evaluates the surrounding traffic, estimates the distance and relative speed of the leading vehicle, and adjusts the ego vehicle's acceleration or braking command.

The simulation uses a fixed time step of 0.05 seconds and supports a 100-second integrated simulation scenario.

## Main Features

- Speed and distance control with multi-vehicle, three-lane traffic simulation.
- Radar measurement noise, delay, dropout, Kalman-based sensor fusion, and fail-safe transitions.
- Adaptive following-distance, cut-in/cut-out, and sudden braking emergency scenarios.
- Autonomous ego lane-changing decisions with relative-speed-based lane safety and collision avoidance/detection.
- Simulation logging, CSV reports, visualization, and deterministic regression/stress tests.

## Visual Results

### 1. Integrated Simulation
The simulation provides a real-time visualization of the ego vehicle, surrounding traffic, lane changes, and system status.

<p align="center">
  <img src="results/acc_overview.png" alt="ACC Simulation Overview" width="850">
</p>

### 2. Vehicle Kinematics and Jerk
Vehicle speed, acceleration, and jerk are recorded to evaluate longitudinal driving behavior.

<p align="center">
  <img src="results/acc_kinematics_jerk.png" alt="Vehicle Kinematics and Jerk" width="850">
</p>

### 3. Lane Changes and Sensor Fail-Safe
This visualization presents lane-changing behavior and sensor state transitions during the simulation.

<p align="center">
  <img src="results/acc_lanes_and_sensor_failsafe.png" alt="Lane Changes and Sensor Fail-Safe" width="850">
</p>

## System Architecture

The project is organized into independent Python modules.

| Module | Responsibility |
|---|---|
| `controller.py` | Longitudinal speed, distance, and safety control |
| `vehicle_model.py` | Vehicle kinematics and engine response |
| `ego_lane_change.py` | Ego vehicle lane-change decisions and corridor safety |
| `traffic_manager.py` | Leading vehicle detection |
| `traffic_lane_change.py` | Traffic vehicle lane-changing behavior |
| `traffic_collision_safety.py` | Collision avoidance and collision detection |
| `sensor.py` | Radar measurements, noise, and delays |
| `sensor_fusion.py` | Radar measurements and motion-model fusion |
| `sensor_manager.py` | Sensor state management and fail-safe transitions |
| `kalman.py` | Kalman filtering experiments |
| `adaptive_controller.py` | Adaptive following-distance experiments |
| `road_conditions.py` | Road friction and stopping-distance experiments |
| `emergency_scenario.py` | Sudden braking scenarios |
| `simulation_logger.py` | Simulation data logging |
| `realtime_simulation.py` | Real-time Pygame simulation |

The main real-time simulation integrates the vehicle model, ACC controller, traffic system, sensor modules, lane-changing logic, and collision-safety mechanisms.

Some modules, including road conditions and adaptive controller experiments, are evaluated separately rather than being directly integrated into the main simulation loop.

## Control Strategy

The main controller is implemented in `src/controller.py`.

It is not a conventional PID controller. Instead, it combines speed tracking, desired following distance, relative speed, and safety-related control logic.

The simulation uses:
- Time step: 0.05 s
- Simulation duration: 100 s
- Initial ego speed: 20 m/s
- Desired speed: 30 m/s
- Comfortable braking limit: -3.5 m/s²
- Emergency braking limit: -8.0 m/s²
- Desired time gap: 1.5 s
- Standstill distance: 5 m

The controller evaluates the leading vehicle and adjusts the acceleration command according to the estimated traffic conditions.

## Sensor Fusion and Fail-Safe Behavior

The perception system uses radar measurements containing:
- Distance to the leading vehicle.
- Relative speed.

Radar measurements are affected by noise, delay, and occasional dropouts.

The `SensorFusion` module combines radar measurements with a vehicle motion model using a Kalman-filter-based prediction and correction process.

When radar measurements are unavailable, the motion model continues predicting the system state.

A separate sensor safety manager handles sensor availability and fail-safe transitions.

### Sensor Estimation Results

| Condition | Distance RMSE |
|---|---|
| Raw radar measurements | 0.5355 m |
| Kalman filtering | 0.3080 m |
| Sensor fusion | 0.3009 m |

Under normal conditions, sensor fusion provides a modest improvement over Kalman filtering alone.

### Sensor Outage Experiment

A five-second sensor outage was evaluated.

| Method | Distance RMSE |
|---|---|
| Kalman hold | 3.2077 m |
| Motion-model-based sensor fusion | 0.7254 m |

The results indicate that motion-model-based prediction improves distance estimation during temporary radar outages.

## Lane-Changing Safety and Collision Prevention

The ego vehicle evaluates adjacent lanes before initiating a lane change.

The safety evaluation considers:
- Front and rear vehicle distances.
- Relative speeds.
- Predicted vehicle positions.
- Lane-changing duration.
- The lateral transition corridor.
- Potential vehicle overlap during the maneuver.

The collision-safety system remains active throughout the simulation.

### Integrated Simulation Results

After updating the lane-change corridor evaluation:

| Metric | Result |
|---|---|
| Simulation duration | 100 s |
| Recorded samples | 2,000 |
| Ego collision-avoidance braking events before correction | 52 |
| Ego collision-avoidance braking events after correction | 0 |
| Detected collisions | 0 |

The reduction in braking events was achieved without disabling the collision-safety mechanism or lowering its safety thresholds.

## Collision Stress Testing

The collision stress test evaluates the system under different traffic configurations and vehicle speed variations.

### Initial Stress Test

| Metric | Result |
|---|---|
| Scenarios | 10 |
| Successful scenarios | 10/10 |
| Collision pairs | 0 |
| Minimum following distance | 9.88 m |

Previously problematic random seeds were also retested:
- 606
- 909
- 1001

All three scenarios completed without collisions.

### Additional Unseen Seed Testing

An additional experiment used 40 previously unseen random seeds (2001–2040).

| Metric | Result |
|---|---|
| Scenarios | 40 |
| Successful scenarios | 40/40 |
| Collision pairs | 0 |
| Minimum following distance | 8.86 m |

These results demonstrate successful collision-free operation under the tested simulation conditions. They do not constitute a guarantee of collision prevention in all possible traffic situations.

## Road Condition Experiments

Road friction experiments are implemented separately in `src/road_conditions.py`.

The experiments evaluate how road surface conditions affect emergency stopping distance.

For an initial speed of 20 m/s, the measured stopping distances were:

| Road Condition | Friction Coefficient | Stopping Distance |
|---|---|---|
| Dry asphalt | 1.00 | 30.94 m |
| Wet asphalt | 0.65 | 44.60 m |
| Snow | 0.30 | 89.67 m |
| Ice | 0.10 | 256.44 m |

The results show a significant increase in stopping distance as road friction decreases.

These experiments are kept separate from the main integrated simulation, which currently uses a fixed dry-road condition.

## Parameter Optimization Experiments

A parameter sweep involving 81 parameter combinations was performed in a separate optimization script to investigate the effect of controller parameter selection on simulation performance.

The optimization experiment is separate from the main real-time simulation.

The results are specific to the tested parameter ranges, scenarios, and evaluation criteria.

## Installation

### Requirements
- Tested on Python 3.14.
- NumPy, Matplotlib, Pillow, Pygame, Pytest.

### 1. Clone the Repository

```bash
git clone https://github.com/yunusemrebututaki/acc-simulation.git
cd acc-simulation
```