import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller


def run_test(initial_gap):
    ego = Vehicle(position=0.0, speed=20.0)
    controller = Controller()

    leader_position = initial_gap
    leader_speed = 0.0

    min_gap = initial_gap
    collision = False
    emergency_activated = False
    emergency_time = None

    time = 0.0
    previous_acceleration = 0.0
    max_jerk = 0.0

    while time < 10.0:
        gap = leader_position - ego.position
        min_gap = min(min_gap, gap)

        if gap <= 0:
            collision = True
            break

        emergency = controller.safety_control(
            gap, ego.speed, leader_speed
        )

        if emergency:
            if not emergency_activated:
                emergency_time = time
            emergency_activated = True
            command = p.brake_emergency
        else:
            command = controller.distance_control(
                ego.speed, gap, leader_speed
            )

        ego.update(command, emergency=emergency)

        jerk = abs(
            (ego.acceleration - previous_acceleration) / p.dt
        )
        max_jerk = max(max_jerk, jerk)
        previous_acceleration = ego.acceleration

        time += p.dt

    return {
        "gap": initial_gap,
        "min_gap": min_gap,
        "final_speed": ego.speed,
        "collision": collision,
        "emergency": emergency_activated,
        "emergency_time": emergency_time,
        "max_jerk": max_jerk,
    }


def main():
    initial_gaps = [10, 15, 20, 25, 30, 40]
    results = [run_test(gap) for gap in initial_gaps]

    print("\nEMERGENCY BRAKING ROBUSTNESS RESULTS")
    print("------------------------------------")
    print(
        f"{'Initial Gap':<13}"
        f"{'Min Gap':<11}"
        f"{'Final Speed':<13}"
        f"{'Emergency':<12}"
        f"{'Collision'}"
    )

    for result in results:
        print(
            f"{result['gap']:<13.1f}"
            f"{result['min_gap']:<11.2f}"
            f"{result['final_speed']:<13.2f}"
            f"{str(result['emergency']):<12}"
            f"{result['collision']}"
        )

    print("\nEMERGENCY ACTIVATION TIMES")
    print("-------------------------")
    for result in results:
        print(
            f"{result['gap']:>2} m: "
            f"{result['emergency_time'] if result['emergency_time'] is not None else 'Not activated'}"
        )

    plt.figure(figsize=(9, 5))
    plt.plot(
        [r["gap"] for r in results],
        [r["min_gap"] for r in results],
        marker="o"
    )
    plt.xlabel("Initial Following Gap (m)")
    plt.ylabel("Minimum Following Gap (m)")
    plt.title("Emergency Braking: Initial Gap Robustness")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig("results/emergency_robustness.png", dpi=300)
    plt.show()


if __name__ == "__main__":
    main()
