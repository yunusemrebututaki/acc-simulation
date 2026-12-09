import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle


def simulate_vehicle_braking(initial_speed, braking_command, emergency):
    vehicle = Vehicle(position=0.0, speed=initial_speed)
    time = 0.0

    while vehicle.speed > 0:
        vehicle.update(braking_command, emergency=emergency)
        time += p.dt

        if time > 30:
            break

    return vehicle.position, time


def simulate_ideal_braking(initial_speed):
    speed = initial_speed
    position = 0.0
    time = 0.0

    while speed > 0:
        speed = max(0.0, speed + p.brake_emergency * p.dt)
        position += speed * p.dt
        time += p.dt

    return position, time


def main():
    initial_speed = 20.0

    comfort_distance, comfort_time = simulate_vehicle_braking(
        initial_speed,
        p.brake_comfort,
        False
    )

    emergency_distance, emergency_time = simulate_vehicle_braking(
        initial_speed,
        p.brake_emergency,
        True
    )

    ideal_distance, ideal_time = simulate_ideal_braking(
        initial_speed
    )

    methods = [
        "Comfort Braking",
        "Emergency Braking",
        "Ideal Instant Braking"
    ]

    distances = [
        comfort_distance,
        emergency_distance,
        ideal_distance
    ]

    times = [
        comfort_time,
        emergency_time,
        ideal_time
    ]

    print("\nBRAKING PERFORMANCE COMPARISON")
    print("--------------------------------")
    print(f"Initial speed: {initial_speed:.2f} m/s\n")

    print(
        f"{'Method':<25}"
        f"{'Distance (m)':<16}"
        f"{'Time (s)'}"
    )

    for method, distance, duration in zip(methods, distances, times):
        print(
            f"{method:<25}"
            f"{distance:<16.2f}"
            f"{duration:.2f}"
        )

    plt.figure(figsize=(9, 5))
    plt.bar(methods, distances)
    plt.ylabel("Stopping Distance (m)")
    plt.title("Comparison of Braking Methods")
    plt.xticks(rotation=10)
    plt.grid(axis="y")
    plt.tight_layout()
    plt.savefig(
        "results/braking_comparison.png",
        dpi=300
    )
    plt.show()


if __name__ == "__main__":
    main()
