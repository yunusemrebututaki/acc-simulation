from pathlib import Path
import csv


RESULTS_DIR = Path("results")
RESULTS_DIR.mkdir(exist_ok=True)

experiments = [
    # Radar and Kalman
    {"Experiment": "Radar Noise", "Scenario": "B - Noisy", "Metric": "Gap RMSE", "Value": 0.497, "Unit": "m"},
    {"Experiment": "Radar Noise", "Scenario": "B - Kalman", "Metric": "Gap RMSE", "Value": 0.237, "Unit": "m"},
    {"Experiment": "Radar Noise", "Scenario": "E - Noisy", "Metric": "Speed RMSE", "Value": 0.302, "Unit": "m/s"},
    {"Experiment": "Radar Noise", "Scenario": "E - Kalman", "Metric": "Speed RMSE", "Value": 0.208, "Unit": "m/s"},

    # Monte Carlo
    {"Experiment": "Monte Carlo", "Scenario": "C - Noisy", "Metric": "Collision Rate", "Value": 18, "Unit": "%"},
    {"Experiment": "Monte Carlo", "Scenario": "C - Kalman", "Metric": "Collision Rate", "Value": 24, "Unit": "%"},

    # Sensor robustness
    {"Experiment": "Sensor Robustness", "Scenario": "B - Fail-safe", "Metric": "Minimum Gap", "Value": 20.04, "Unit": "m"},
    {"Experiment": "Sensor Robustness", "Scenario": "E - Fail-safe", "Metric": "Minimum Gap", "Value": 7.26, "Unit": "m"},

    # Emergency braking
    {"Experiment": "Severe Emergency Braking", "Scenario": "Three Vehicles", "Metric": "Minimum Following Gap", "Value": 4.54, "Unit": "m"},
    {"Experiment": "Emergency Braking Distance", "Scenario": "20 m/s", "Metric": "Stopping Distance", "Value": 30.94, "Unit": "m"},
    {"Experiment": "Braking Comparison", "Scenario": "Comfort Braking", "Metric": "Stopping Distance", "Value": 70.70, "Unit": "m"},
    {"Experiment": "Braking Comparison", "Scenario": "Emergency Braking", "Metric": "Stopping Distance", "Value": 30.94, "Unit": "m"},
    {"Experiment": "Braking Comparison", "Scenario": "Ideal Instant Braking", "Metric": "Stopping Distance", "Value": 24.50, "Unit": "m"},

    # Adaptive time gap
    {"Experiment": "Adaptive Time Gap", "Scenario": "A - Adaptive", "Metric": "Minimum Gap", "Value": 42.50, "Unit": "m"},
    {"Experiment": "Adaptive Time Gap", "Scenario": "B - Adaptive", "Metric": "Minimum Gap", "Value": 22.73, "Unit": "m"},
    {"Experiment": "Adaptive Time Gap", "Scenario": "C - Adaptive", "Metric": "Minimum Gap", "Value": 8.66, "Unit": "m"},
    {"Experiment": "Adaptive Time Gap", "Scenario": "D - Adaptive", "Metric": "Minimum Gap", "Value": 5.65, "Unit": "m"},
    {"Experiment": "Adaptive Time Gap", "Scenario": "E - Adaptive", "Metric": "Minimum Gap", "Value": 8.22, "Unit": "m"},

    # Road conditions
    {"Experiment": "Road Conditions", "Scenario": "Dry", "Metric": "Stopping Distance", "Value": 30.94, "Unit": "m"},
    {"Experiment": "Road Conditions", "Scenario": "Wet", "Metric": "Stopping Distance", "Value": 44.60, "Unit": "m"},
    {"Experiment": "Road Conditions", "Scenario": "Snow", "Metric": "Stopping Distance", "Value": 89.67, "Unit": "m"},
    {"Experiment": "Road Conditions", "Scenario": "Ice", "Metric": "Stopping Distance", "Value": 256.44, "Unit": "m"},

    # Traffic management
    {"Experiment": "Cut-in / Cut-out", "Scenario": "Traffic Events", "Metric": "Detected Events", "Value": 4, "Unit": "events"},

    # Sensor fusion
    {"Experiment": "Sensor Fusion", "Scenario": "Normal Operation", "Metric": "Raw Radar RMSE", "Value": 0.5355, "Unit": "m"},
    {"Experiment": "Sensor Fusion", "Scenario": "Normal Operation", "Metric": "Kalman RMSE", "Value": 0.3080, "Unit": "m"},
    {"Experiment": "Sensor Fusion", "Scenario": "Normal Operation", "Metric": "Fusion RMSE", "Value": 0.3009, "Unit": "m"},
    {"Experiment": "Sensor Fusion", "Scenario": "5 s Outage", "Metric": "Kalman Hold RMSE", "Value": 3.2077, "Unit": "m"},
    {"Experiment": "Sensor Fusion", "Scenario": "5 s Outage", "Metric": "Fusion RMSE", "Value": 0.7254, "Unit": "m"},

    # Parameter optimization
    {"Experiment": "Parameter Optimization", "Scenario": "81 Combinations", "Metric": "Baseline Score", "Value": 12.0728, "Unit": "score"},
    {"Experiment": "Parameter Optimization", "Scenario": "81 Combinations", "Metric": "Optimized Score", "Value": 10.1440, "Unit": "score"},
    {"Experiment": "Parameter Optimization", "Scenario": "81 Combinations", "Metric": "Score Improvement", "Value": 15.98, "Unit": "%"},

    # Integrated simulation and collision stress test (verified runs)
    {"Experiment": "Integrated Simulation (100 s)", "Scenario": "2000 Samples", "Metric": "Ego CAB Events", "Value": 0, "Unit": "events"},
    {"Experiment": "Integrated Simulation (100 s)", "Scenario": "2000 Samples", "Metric": "Collisions", "Value": 0, "Unit": "collisions"},
    {"Experiment": "Collision Stress Test", "Scenario": "10 Seeds (incl. 606, 909, 1001)", "Metric": "Collision-Free Scenarios", "Value": 10, "Unit": "scenarios"},
    {"Experiment": "Collision Stress Test", "Scenario": "10 Seeds (incl. 606, 909, 1001)", "Metric": "Worst Minimum Gap", "Value": 9.88, "Unit": "m"},
]


def generate_csv():
    path = RESULTS_DIR / "project_performance_summary.csv"

    with open(path, "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=[
                "Experiment",
                "Scenario",
                "Metric",
                "Value",
                "Unit"
            ]
        )

        writer.writeheader()
        writer.writerows(experiments)

    return path


def generate_report():
    path = RESULTS_DIR / "project_performance_summary.txt"

    report = """
ACC SIMULATION PROJECT
GENERAL PERFORMANCE REPORT
==========================

1. RADAR NOISE AND KALMAN FILTER

Scenario B:
Noisy gap estimation RMSE: 0.497 m
Kalman gap estimation RMSE: 0.237 m

Scenario E:
Noisy speed estimation RMSE: 0.302 m/s
Kalman speed estimation RMSE: 0.208 m/s

The Kalman filter improves some estimation metrics,
but does not improve every safety metric.

2. MONTE CARLO ANALYSIS

Scenario C:
Noisy collision rate: 18%
Kalman collision rate: 24%

This result demonstrates that better state estimation
does not automatically guarantee better vehicle safety.

3. SENSOR ROBUSTNESS

Scenario B:
Fail-safe minimum gap: 20.04 m
Fail-safe activation duration: 2.55 s

Scenario E:
Fail-safe minimum gap: 7.26 m
Fail-safe activation duration: 2.55 s

4. MULTI-VEHICLE AND EMERGENCY BRAKING

Three-vehicle severe braking experiment:
Final ego speed: 0.00 m/s
Final leader speed: 0.00 m/s
Minimum following gap: 4.54 m
Maximum jerk: 12.83 m/s^3
Collision: False
Emergency braking activations: 42

5. EMERGENCY BRAKING ROBUSTNESS

Initial gap     Minimum gap     Collision
10 m            -0.47 m         Yes
15 m            -0.44 m         Yes
20 m            -0.42 m         Yes
25 m            -0.43 m         Yes
30 m            -0.04 m         Yes
40 m             6.23 m         No

6. EMERGENCY BRAKING DISTANCE

Initial speed   Stopping distance   Stopping time
10 m/s          8.96 m              1.60 s
15 m/s         18.38 m              2.25 s
20 m/s         30.94 m              2.85 s
25 m/s         46.63 m              3.50 s
30 m/s         65.44 m              4.10 s

7. BRAKING METHOD COMPARISON

Method                  Distance       Time
Comfort braking         70.70 m        6.45 s
Emergency braking       30.94 m        2.85 s
Ideal instant braking   24.50 m        2.55 s

8. ADAPTIVE TIME GAP

Adaptive controller minimum gaps:
Scenario A: 42.50 m
Scenario B: 22.73 m
Scenario C: 8.66 m
Scenario D: 5.65 m
Scenario E: 8.22 m

The adaptive controller changes its following time gap
according to the relative speed between vehicles.
Its performance varies across scenarios.

9. ROAD CONDITIONS

Emergency stopping distance at initial speed 20 m/s:
Dry asphalt: 30.94 m
Wet asphalt: 44.60 m
Snow: 89.67 m
Ice: 256.44 m

These are simulation-specific results based on the
friction coefficients used in this project.

10. CUT-IN / CUT-OUT DETECTION

The traffic manager detects changes in the leading
vehicle, including cut-in and cut-out events.

The test includes initial leader acquisition,
cut-in, cut-out and loss of the leading vehicle.

11. SENSOR FUSION

Normal operation:
Raw radar RMSE: 0.5355 m
Kalman RMSE: 0.3080 m
Sensor fusion RMSE: 0.3009 m

Five-second radar outage:
Kalman hold RMSE: 3.2077 m
Sensor fusion RMSE: 0.7254 m

The fusion model uses motion prediction when radar
measurements are unavailable.

12. AUTOMATED PARAMETER OPTIMIZATION

81 parameter combinations were evaluated across
five traffic scenarios.

Baseline score: 12.0728
Optimized score: 10.1440
Score improvement: 15.98%

Best tested parameters:
kp_speed: 0.50
k_gap: 0.25
k_speed_diff: 0.50
time_gap: 1.80

The selected combination is the best among the tested
grid values, not a mathematically proven global optimum.

13. INTEGRATED SIMULATION AND STRESS TEST VERIFICATION

100 s integrated simulation (2000 samples):
Ego collision-avoidance braking events: 0
Collisions: 0

Collision stress test (10 seeds including 606, 909, 1001):
Collision-free scenarios: 10/10 (PASS)
Total collision pairs: 0
Worst minimum gap: 9.88 m

14. GENERAL CONCLUSION

The project implements an adaptive cruise control
simulation with vehicle dynamics, radar noise,
Kalman filtering, sensor fusion, sensor delay and
dropout handling, fail-safe behavior, multi-vehicle
tracking, cut-in/cut-out detection, adaptive time gap,
road friction modeling, emergency braking and
automated parameter optimization.

The experiments demonstrate improvements in some
estimation and control metrics. However, collision
tests, short following distances and high jerk during
emergency braking reveal limitations.

All reported values are specific to the simulation
parameters and scenarios. They do not establish
real-world vehicle safety or performance.

==========================
END OF REPORT
"""

    path.write_text(report.strip(), encoding="utf-8")
    return path


if __name__ == "__main__":
    report_path = generate_report()
    csv_path = generate_csv()

    print("\nPROJECT REPORT GENERATED")
    print("------------------------")
    print(f"Text report: {report_path}")
    print(f"CSV report:  {csv_path}")
    print(f"Recorded experiment results: {len(experiments)}")
