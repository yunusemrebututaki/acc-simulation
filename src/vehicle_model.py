import numpy as np

from src import parameters as p
from src.road_conditions import get_road_condition


class Vehicle:

    def __init__(self, position=None, speed=None, road_condition="dry"):

        self.position = (
            p.ego_initial_position if position is None else position
        )

        self.speed = (
            p.ego_initial_speed if speed is None else speed
        )

        self.acceleration = 0.0

        self.set_road_condition(road_condition)

    def set_road_condition(self, road_condition):

        condition = get_road_condition(road_condition)

        self.road_condition = road_condition
        self.road_friction = condition["friction"]
        self.road_name = condition["name"]

    def update(self, acceleration_command, emergency=False):

        # Yol tutuşuna göre frenleme sınırlarını hesapla
        comfort_brake = p.brake_comfort * self.road_friction
        emergency_brake = p.brake_emergency * self.road_friction

        minimum = (
            emergency_brake if emergency else comfort_brake
        )

        acceleration_command = np.clip(
            acceleration_command,
            minimum,
            p.accel_max
        )

        # Motor gecikmesini uygula
        target_acceleration = self.acceleration + (
            acceleration_command - self.acceleration
        ) * p.dt / p.engine_lag

        # Acil fren dışında jerk sınırını uygula
        if not emergency:

            max_change = p.jerk_limit * p.dt

            target_acceleration = np.clip(
                target_acceleration,
                self.acceleration - max_change,
                self.acceleration + max_change
            )

        self.acceleration = target_acceleration

        # Hız ve konumu güncelle
        self.speed = max(
            0.0,
            self.speed + self.acceleration * p.dt
        )

        self.position += self.speed * p.dt

        return {
            "position": self.position,
            "speed": self.speed,
            "acceleration": self.acceleration
        }


if __name__ == "__main__":

    vehicle = Vehicle()

    time = np.arange(0, 10 + p.dt, p.dt)

    speeds = []
    accelerations = []

    for _ in time:
        result = vehicle.update(1.0)

        speeds.append(result["speed"])
        accelerations.append(result["acceleration"])

    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(10, 8))

    axes[0].plot(time, speeds)
    axes[0].set_title("Vehicle Speed")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].grid(True)

    axes[1].plot(time, accelerations)
    axes[1].set_title("Vehicle Acceleration")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Acceleration (m/s²)")
    axes[1].grid(True)

    plt.tight_layout()
    plt.savefig("results/vehicle_model_test.png", dpi=150)
    plt.show()

    print(f"Final speed: {vehicle.speed:.2f} m/s")
    print(f"Final acceleration: {vehicle.acceleration:.2f} m/s²")
