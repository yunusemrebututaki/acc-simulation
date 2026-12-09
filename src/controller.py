import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.scenarios import generate_scenario


class Controller:

    def speed_control(self, current_speed):
        return p.kp_speed * (p.set_speed - current_speed)

    def distance_control(self, current_speed, gap, lead_speed):
        speed_command = self.speed_control(current_speed)

        if gap > p.radar_range:
            return speed_command

        target_gap = p.standstill_gap + p.time_gap * current_speed

        gap_command = (
            p.k_gap * (gap - target_gap)
            + p.k_speed_diff * (lead_speed - current_speed)
        )

        return min(speed_command, gap_command)

    def safety_control(self, gap, ego_speed, lead_speed):
        closing_speed = ego_speed - lead_speed

        if gap <= 0:
            return True

        if closing_speed > 0:
            ttc = gap / closing_speed

            if ttc < 2.0:
                return True

        return False


def run_scenario(scenario_name):

    vehicle = Vehicle()
    controller = Controller()

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    lead_data = generate_scenario(scenario_name, time)

    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    ego_speeds = []
    gaps = []
    accelerations = []
    emergency_events = []

    collision = False

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        # E senaryosunda araya giren aracın konumunu
        # gerçek ego aracının konumuna göre hesapla
        if scenario_name == "E":

            if i < cut_in_index:
                current_lead_position = original_position[i]

            elif i == cut_in_index:
                current_lead_position = vehicle.position + p.cut_in_gap

            else:
                current_lead_position += lead_speed[i - 1] * p.dt

            lead_position = current_lead_position

        else:
            lead_position = original_position[i]

        gap = lead_position - vehicle.position

        emergency = controller.safety_control(
            gap,
            vehicle.speed,
            lead_speed[i]
        )

        command = controller.distance_control(
            vehicle.speed,
            gap,
            lead_speed[i]
        )

        if emergency:
            command = p.brake_emergency

        result = vehicle.update(
            command,
            emergency=emergency
        )

        if gap < 0:
            collision = True

        ego_speeds.append(result["speed"])
        gaps.append(gap)
        accelerations.append(result["acceleration"])
        emergency_events.append(emergency)

    target_gaps = [
        p.standstill_gap + p.time_gap * speed
        for speed in ego_speeds
    ]

    fig, axes = plt.subplots(3, 1, figsize=(11, 12))

    axes[0].plot(time, ego_speeds, label="Ego Vehicle")
    axes[0].plot(time, lead_speed, "--", label="Lead Vehicle")
    axes[0].set_title(f"Scenario {scenario_name} - Speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(time, gaps, label="Actual Distance")
    axes[1].plot(time, target_gaps, "--", label="Target Distance")
    axes[1].axhline(
        p.standstill_gap,
        linestyle=":",
        label="Standstill Gap"
    )
    axes[1].set_title("Following Distance")
    axes[1].set_ylabel("Distance (m)")
    axes[1].grid(True)
    axes[1].legend()

    axes[2].plot(time, accelerations, label="Actual Acceleration")
    axes[2].axhline(
        p.brake_comfort,
        linestyle="--",
        label="Comfort Brake Limit"
    )
    axes[2].axhline(
        p.brake_emergency,
        linestyle=":",
        label="Emergency Brake Limit"
    )
    axes[2].set_title("Acceleration and Braking")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].grid(True)
    axes[2].legend()

    plt.tight_layout()
    plt.savefig(
        f"results/safety_scenario_{scenario_name}.png",
        dpi=150
    )
    plt.show()

    print(f"\nScenario {scenario_name}")
    print(f"Collision: {'YES' if collision else 'NO'}")
    print(f"Minimum distance: {min(gaps):.2f} m")
    print(f"Final ego speed: {ego_speeds[-1]:.2f} m/s")
    print(f"Final lead speed: {lead_speed[-1]:.2f} m/s")
    print(f"Emergency braking activated: {'YES' if any(emergency_events) else 'NO'}")


if __name__ == "__main__":

    for scenario in ["C", "D", "E"]:
        run_scenario(scenario)
