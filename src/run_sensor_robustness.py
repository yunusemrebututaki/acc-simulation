import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.scenarios import generate_scenario
from src.sensor import RadarSensor
from src.sensor_manager import SensorSafetyManager


def run_simulation(scenario_name, mode, seed=42):

    vehicle = Vehicle()
    controller = Controller()

    sensor = None
    safety_manager = None

    if mode == "Noisy":
        sensor = RadarSensor(
            delay_seconds=0,
            dropout_probability=0,
            seed=seed
        )

    elif mode in ["Delayed + Dropout", "Fail-safe"]:
        sensor = RadarSensor(
            delay_seconds=0.2,
            dropout_probability=0.05,
            seed=seed
        )

    if mode == "Fail-safe":
        safety_manager = SensorSafetyManager(
            hold_duration=0.5,
            fail_safe_acceleration=-2.0
        )

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    lead_data = generate_scenario(scenario_name, time)

    lead_speed = np.asarray(lead_data["speed"])
    lead_position = np.asarray(lead_data["position"])

    ego_speeds = []
    gaps = []
    accelerations = []

    missing_measurements = 0
    failsafe_steps = 0
    degraded_steps = 0

    last_measurement = None

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        if scenario_name == "E":

            if i < cut_in_index:
                current_lead_position = lead_position[i]

            elif i == cut_in_index:
                current_lead_position = vehicle.position + p.cut_in_gap

            else:
                current_lead_position += lead_speed[i - 1] * p.dt

            current_lead = current_lead_position

        else:
            current_lead = lead_position[i]

        true_gap = current_lead - vehicle.position
        true_relative_speed = lead_speed[i] - vehicle.speed

        if mode == "Ideal":
            measured = (true_gap, true_relative_speed)

        else:
            measured = sensor.measure(
                true_gap,
                true_relative_speed
            )

        # Her iki gecikmeli modda da aynı zorunlu
        # sensör kesintisi uygulanır.
        if (
            mode in ["Delayed + Dropout", "Fail-safe"]
            and 35.0 <= time[i] < 38.0
        ):
            measured = None

        if measured is None:
            missing_measurements += 1

        # Fail-safe yönetimi
        if safety_manager is not None:

            safety_result = safety_manager.update(
                measured,
                time[i]
            )

            if safety_result["state"] == "FAILSAFE":

                failsafe_steps += 1

                result = vehicle.update(
                    safety_result["acceleration_command"],
                    emergency=False
                )

                ego_speeds.append(result["speed"])
                gaps.append(true_gap)
                accelerations.append(result["acceleration"])

                continue

            if safety_result["state"] == "DEGRADED":
                degraded_steps += 1

            control_measurement = safety_result["measurement"]

        else:

            if measured is None:

                if last_measurement is None:
                    control_gap = p.radar_range + 1
                    control_relative_speed = 0.0

                else:
                    control_gap, control_relative_speed = last_measurement

            else:
                control_gap, control_relative_speed = measured
                last_measurement = measured

            control_measurement = (
                control_gap,
                control_relative_speed
            )

        if control_measurement is None:

            control_gap = p.radar_range + 1
            control_relative_speed = 0.0

        else:
            control_gap, control_relative_speed = control_measurement

        estimated_lead_speed = (
            vehicle.speed + control_relative_speed
        )

        emergency = controller.safety_control(
            control_gap,
            vehicle.speed,
            estimated_lead_speed
        )

        command = controller.distance_control(
            vehicle.speed,
            control_gap,
            estimated_lead_speed
        )

        if emergency:
            command = p.brake_emergency

        result = vehicle.update(
            command,
            emergency=emergency
        )

        ego_speeds.append(result["speed"])
        gaps.append(true_gap)
        accelerations.append(result["acceleration"])

    accelerations = np.asarray(accelerations)
    gaps = np.asarray(gaps)

    jerk = np.diff(accelerations) / p.dt

    return {
        "speed": np.asarray(ego_speeds),
        "gap": gaps,
        "acceleration": accelerations,
        "minimum_gap": float(np.min(gaps)),
        "collision": bool(np.any(gaps < 0)),
        "max_jerk": float(np.max(np.abs(jerk))),
        "missing": missing_measurements,
        "failsafe_steps": failsafe_steps,
        "degraded_steps": degraded_steps
    }


def main():

    modes = [
        "Ideal",
        "Noisy",
        "Delayed + Dropout",
        "Fail-safe"
    ]

    for scenario in ["B", "E"]:

        results = {}

        for mode in modes:
            results[mode] = run_simulation(
                scenario,
                mode,
                seed=42
            )

        time = np.arange(
            0,
            p.simulation_time + p.dt,
            p.dt
        )

        fig, axes = plt.subplots(3, 1, figsize=(12, 10))

        for mode in modes:

            result = results[mode]

            axes[0].plot(
                time,
                result["speed"],
                label=mode
            )

            axes[1].plot(
                time,
                result["gap"],
                label=mode
            )

            axes[2].plot(
                time,
                result["acceleration"],
                label=mode
            )

        axes[0].set_title(
            f"Scenario {scenario} - Ego Speed"
        )
        axes[0].set_ylabel("Speed (m/s)")
        axes[0].grid(True)
        axes[0].legend()

        axes[1].set_title("Actual Following Distance")
        axes[1].set_ylabel("Distance (m)")
        axes[1].grid(True)
        axes[1].legend()

        axes[2].set_title("Vehicle Acceleration")
        axes[2].set_xlabel("Time (s)")
        axes[2].set_ylabel("Acceleration (m/s²)")
        axes[2].grid(True)
        axes[2].legend()

        plt.tight_layout()

        plt.savefig(
            f"results/sensor_failsafe_{scenario}.png",
            dpi=150
        )

        plt.close(fig)

        print(f"\nScenario {scenario}")

        print(
            f"{'Mode':<24}"
            f"{'Min Gap':<12}"
            f"{'Max Jerk':<12}"
            f"{'Collision':<12}"
            f"{'Missing':<12}"
            f"{'Failsafe (s)'}"
        )

        for mode in modes:

            result = results[mode]

            failsafe_duration = (
                result["failsafe_steps"] * p.dt
            )

            print(
                f"{mode:<24}"
                f"{result['minimum_gap']:<12.2f}"
                f"{result['max_jerk']:<12.2f}"
                f"{str(result['collision']):<12}"
                f"{result['missing']:<12}"
                f"{failsafe_duration:.2f}"
            )

    print("\nSensor fail-safe experiments completed.")
    print("Graphs saved in results/.")


if __name__ == "__main__":
    main()
