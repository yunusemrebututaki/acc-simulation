from pathlib import Path
import compileall


required_files = [
    # Core system
    "src/__init__.py",
    "src/parameters.py",
    "src/scenarios.py",
    "src/vehicle_model.py",
    "src/controller.py",
    "src/metrics.py",

    # Sensor system
    "src/kalman.py",
    "src/sensor.py",
    "src/sensor_manager.py",
    "src/sensor_fusion.py",

    # Adaptive control and road conditions
    "src/adaptive_controller.py",
    "src/road_conditions.py",

    # Traffic and vehicle management
    "src/traffic_manager.py",
    "src/traffic_scenario.py",
    "src/traffic_collision_safety.py",
    "src/traffic_lane_change.py",
    "src/emergency_scenario.py",

    # Lane management
    "src/road_network.py",
    "src/lane_changing.py",
    "src/lane_keeping.py",
    "src/ego_lane_change.py",

    # Real-time simulation and logging
    "src/realtime_simulation.py",
    "src/simulation_logger.py",

    # Main simulation experiments
    "src/run_multi_vehicle.py",
    "src/run_experiments.py",
    "src/run_monte_carlo.py",
    "src/run_sensor_experiments.py",
    "src/run_sensor_robustness.py",
    "src/run_emergency_robustness.py",
    "src/run_braking_distance.py",
    "src/run_braking_comparison.py",
    "src/run_cut_in_out.py",

    # New extensions
    "src/run_adaptive_time_gap.py",
    "src/run_road_conditions.py",
    "src/run_sensor_fusion_comparison.py",
    "src/run_sensor_fusion_dropout.py",
    "src/run_parameter_optimization.py",
    "src/run_optimization_validation.py",
    "src/run_collision_robustness.py",
    "src/run_collision_stress_test.py",
    "src/run_controlled_scenarios.py",
    "src/run_lane_acc_integration.py",
    "src/run_ego_lane_acc.py",

    # Project utilities
    "src/generate_visuals.py",
    "src/generate_project_report.py",
    "src/inventory_results.py",
    "src/validate_project.py",

    # Test files
    "test_integrated_lane_safety.py",
    "test_project_components.py",

    # Dependencies and packaging
    "requirements.txt",
    "setup.py"
]


print("\nPROJECT INTEGRITY CHECK")
print("-----------------------")

missing = []

for filename in required_files:
    path = Path(filename)

    if path.exists() and path.is_file() and path.stat().st_size > 0:
        print(f"[OK] {filename}")
    else:
        print(f"[MISSING] {filename}")
        missing.append(filename)


print("\nPYTHON SYNTAX CHECK")
print("-------------------")

syntax_ok = compileall.compile_dir(
    "src",
    quiet=1,
    force=True
)

print(
    "Python syntax:",
    "PASSED" if syntax_ok else "FAILED"
)


print("\nFINAL STATUS")
print("------------")

if not missing and syntax_ok:
    print("PROJECT INTEGRITY: PASSED")
else:
    print("PROJECT INTEGRITY: NEEDS ATTENTION")

    if missing:
        print("\nMissing files:")

        for filename in missing:
            print("-", filename)

    if not syntax_ok:
        print("Python syntax errors detected.")

print("\nREADME status: Deferred until documentation stage.")