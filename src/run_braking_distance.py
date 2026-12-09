import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle


def run_braking_test(initial_speed):
    vehicle = Vehicle(position=0.0, speed=initial_speed)

    time = 0.0
    max_braking_acceleration = 0.0

    while vehicle.speed > 0:
        result = vehicle.update(
            p.brake_emergency,
            emergency=True
        )

        max_braking_acceleration = min(
            max_braking_acceleration,
            vehicle.acceleration
        )

        time += p.dt

        if time > 30:
            break

    return {
        "initial_speed": initial_speed,
        "distance": vehicle.position,
        "time": time,
        "final_speed": vehicle.speed,
        "max_acceleration": max_braking_acceleration
    }


def main():
    speeds = [10, 15, 20, 25, 30]

    results = [
        run_braking_test(speed)
        for speed in speeds
    ]

    print("\nEMERGENCY BRAKING DISTANCE RESULTS")
    print("----------------------------------")
    print(
        f"{'Initial Speed':<16}"
        f"{'Stopping Distance':<20}"
        f"{'Stopping Time':<16}"
        f"{'Final Speed'}"
    )

    for result in results:
        print(
            f"{result['initial_speed']:<16.1f}"
            f"{result['distance']:<20.2f}"
            f"{result['time']:<16.2f}"
            f"{result['final_speed']:.2f}"
        )

    plt.figure(figsize=(9, 5))

    plt.plot(
        speeds,
        [r["distance"] for r in results],
        marker="o"
    )

    plt.xlabel("Initial Speed (m/s)")
    plt.ylabel("Stopping Distance (m)")
    plt.title("Emergency Braking Distance vs Initial Speed")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(
        "results/emergency_braking_distance.png",
        dpi=300
    )
    plt.show()


if __name__ == "__main__":
    main()
