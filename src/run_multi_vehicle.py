import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller


def run_simulation():
    ego = Vehicle()
    controller = Controller()

    time = np.arange(0, p.simulation_time + p.dt, p.dt)

    vehicles = {
        "Vehicle A": {"position": 80.0, "speed": 18.0, "lane": 0},
        "Vehicle B": {"position": 100.0, "speed": 22.0, "lane": 1},
        "Vehicle C": {"position": 240.0, "speed": 19.0, "lane": 1}
    }

    ego_speeds = []
    gaps = []
    accelerations = []
    leader_speeds = []
    emergency_events = []

    for current_time in time:

        # Vehicle C sert fren yapar.
        if current_time >= 65.0:
            vehicles["Vehicle C"]["speed"] = max(
                0.0,
                19.0 - 12.0 * (current_time - 65.0)
            )

        if current_time >= 25.0:
            vehicles["Vehicle A"]["lane"] = 1
            vehicles["Vehicle B"]["lane"] = 0

        if current_time >= 45.0:
            vehicles["Vehicle B"]["lane"] = 1
            vehicles["Vehicle C"]["lane"] = 0

        candidates = []

        for name, data in vehicles.items():
            gap = data["position"] - ego.position

            if data["lane"] == 0 and gap > 0:
                candidates.append((gap, name, data))

        if candidates:
            candidates.sort(key=lambda item: item[0])
            gap, leader_name, leader = candidates[0]

            emergency = controller.safety_control(
                gap, ego.speed, leader["speed"]
            )

            command = controller.distance_control(
                ego.speed, gap, leader["speed"]
            )

            if emergency:
                command = p.brake_emergency
                emergency_events.append(current_time)

            current_leader_speed = leader["speed"]

        else:
            gap = np.nan
            emergency = False
            command = controller.speed_control(ego.speed)
            current_leader_speed = np.nan

        result = ego.update(command, emergency=emergency)

        for data in vehicles.values():
            data["position"] += data["speed"] * p.dt

        ego_speeds.append(result["speed"])
        gaps.append(gap)
        accelerations.append(result["acceleration"])
        leader_speeds.append(current_leader_speed)

    ego_speeds = np.asarray(ego_speeds)
    gaps = np.asarray(gaps)
    accelerations = np.asarray(accelerations)
    leader_speeds = np.asarray(leader_speeds)

    valid_gaps = gaps[~np.isnan(gaps)]
    jerk = np.diff(accelerations) / p.dt

    print("\nSEVERE EMERGENCY BRAKING RESULTS")
    print("--------------------------------")
    print(f"Final ego speed: {ego_speeds[-1]:.2f} m/s")
    print(f"Final leader speed: {leader_speeds[-1]:.2f} m/s")
    print(f"Minimum following gap: {np.min(valid_gaps):.2f} m")
    print(f"Maximum jerk: {np.max(np.abs(jerk)):.2f} m/s^3")
    print(f"Collision: {np.any(valid_gaps <= 0)}")
    print(f"Emergency braking activations: {len(emergency_events)}")

    if emergency_events:
        print(f"First emergency braking: {emergency_events[0]:.2f} s")

    print("\nBRAKING EVENT")
    print("-------------")
    print("Start time: 65.00 s")
    print("Braking acceleration: -12.00 m/s^2")
    print("Target speed: 0.00 m/s")

    fig, axes = plt.subplots(4, 1, figsize=(11, 12))

    axes[0].plot(time, ego_speeds, label="Ego Vehicle")
    axes[0].plot(time, leader_speeds, label="Leading Vehicle")
    axes[0].set_title("Vehicle Speed Comparison")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(time, gaps)
    axes[1].axvline(65.0, linestyle="--")
    axes[1].set_title("Following Distance")
    axes[1].set_ylabel("Gap (m)")
    axes[1].grid(True)

    axes[2].plot(time, accelerations)
    axes[2].axvline(65.0, linestyle="--")
    axes[2].set_title("Ego Vehicle Acceleration")
    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].grid(True)

    axes[3].plot(time, np.append(0, jerk))
    axes[3].axvline(65.0, linestyle="--")
    axes[3].set_title("Ego Vehicle Jerk")
    axes[3].set_xlabel("Time (s)")
    axes[3].set_ylabel("Jerk (m/s³)")
    axes[3].grid(True)

    plt.tight_layout()
    plt.savefig("results/severe_emergency_braking.png", dpi=300)
    plt.show()


if __name__ == "__main__":
    run_simulation()
