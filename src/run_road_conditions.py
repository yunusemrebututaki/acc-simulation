import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle


def simulate_braking(road_condition, initial_speed=20.0):

    vehicle = Vehicle(
        position=0.0,
        speed=initial_speed,
        road_condition=road_condition
    )

    time = 0.0
    stopping_distance = 0.0
    stopping_time = 0.0

    while vehicle.speed > 0 and time < 60:

        previous_position = vehicle.position

        result = vehicle.update(
            p.brake_emergency,
            emergency=True
        )

        stopping_distance = result["position"]
        time += p.dt

    stopping_time = time

    return {
        "road": vehicle.road_name,
        "friction": vehicle.road_friction,
        "distance": stopping_distance,
        "time": stopping_time,
        "final_speed": vehicle.speed
    }


def main():

    conditions = ["dry", "wet", "snow", "ice"]

    results = {}

    for condition in conditions:
        results[condition] = simulate_braking(condition)

    header = (
        f"{'Road Condition':<18}"
        f"{'Friction':<12}"
        f"{'Stopping Distance':<20}"
        f"{'Stopping Time':<16}"
        f"{'Final Speed':<12}"
    )

    lines = [header, "-" * len(header)]

    for condition, result in results.items():

        line = (
            f"{result['road']:<18}"
            f"{result['friction']:<12.2f}"
            f"{result['distance']:<20.2f}"
            f"{result['time']:<16.2f}"
            f"{result['final_speed']:<12.2f}"
        )

        lines.append(line)

    report = "\n".join(lines)

    print("\nROAD CONDITION BRAKING COMPARISON")
    print("--------------------------------")
    print(report)

    with open(
        "results/road_condition_results.txt",
        "w",
        encoding="utf-8"
    ) as file:
        file.write(report)

    names = [results[c]["road"] for c in conditions]
    distances = [results[c]["distance"] for c in conditions]

    plt.figure(figsize=(10, 6))
    plt.bar(names, distances)
    plt.title("Emergency Braking Distance by Road Condition")
    plt.xlabel("Road Condition")
    plt.ylabel("Stopping Distance (m)")
    plt.grid(axis="y")
    plt.tight_layout()
    plt.savefig(
        "results/road_condition_braking.png",
        dpi=150
    )
    plt.close()

    print("\nReport and graph saved successfully.")


if __name__ == "__main__":
    main()
