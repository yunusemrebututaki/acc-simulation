import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p


def calculate_position(speed):
    # Hızlardan konum hesapla
    position = np.zeros(len(speed))

    for i in range(1, len(speed)):
        position[i] = position[i - 1] + (
            (speed[i - 1] + speed[i]) / 2
        ) * p.dt

    return position


def scenario_a(time):
    # Sabit hızlı araç
    return np.full(len(time), p.lead_initial_speed)


def scenario_b(time):
    # Yavaşlayan ve tekrar hızlanan araç
    speed = np.full(len(time), p.lead_initial_speed)

    speed[time >= 20.0] = 15.0
    speed[time >= 50.0] = 25.0

    return speed


def scenario_c(time):
    # Sert fren yapan ve tekrar hızlanan araç
    speed = np.full(len(time), p.lead_initial_speed)

    speed[time >= 30.0] = 5.0
    speed[time >= 45.0] = 25.0

    return speed


def scenario_d(time):
    # Dur-kalk yapan araç
    speed = np.full(len(time), p.lead_initial_speed)

    brake_start = 20.0
    braking_time = p.lead_initial_speed / 2.0
    stop_start = brake_start + braking_time
    acceleration_start = stop_start + p.stop_duration

    braking = (time >= brake_start) & (time < stop_start)
    stopped = (time >= stop_start) & (time < acceleration_start)
    accelerating = time >= acceleration_start

    speed[braking] = (
        p.lead_initial_speed - 2.0 * (time[braking] - brake_start)
    )

    speed[stopped] = 0.0

    speed[accelerating] = np.minimum(
        1.5 * (time[accelerating] - acceleration_start),
        p.lead_initial_speed
    )

    return speed


def scenario_e(time, ego_position=None):
    # Araya yeni bir aracın girmesi
    speed = scenario_a(time).copy()

    if ego_position is None:
        ego_position = (
            p.ego_initial_position + p.ego_initial_speed * time
        )

    position = calculate_position(speed) + p.lead_initial_gap

    cut_in_index = np.searchsorted(time, p.cut_in_time)

    speed[cut_in_index:] = p.cut_in_speed

    position[cut_in_index:] = (
        ego_position[cut_in_index] + p.cut_in_gap
        + p.cut_in_speed * (time[cut_in_index:] - p.cut_in_time)
    )

    return speed, position


def generate_scenario(name, time, ego_position=None):
    # Seçilen senaryonun hız ve konumunu üret
    scenarios = {
        "A": scenario_a,
        "B": scenario_b,
        "C": scenario_c,
        "D": scenario_d
    }

    if name == "E":
        speed, position = scenario_e(time, ego_position)
    elif name in scenarios:
        speed = scenarios[name](time)
        position = calculate_position(speed) + p.lead_initial_gap
    else:
        raise ValueError("Senaryo A, B, C, D veya E olmalı.")

    return {
        "speed": speed,
        "position": position
    }


if __name__ == "__main__":

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    # Kontrol grafiği için yaklaşık ego konumu
    ego_position = (
        p.ego_initial_position + p.ego_initial_speed * time
    )

    fig, axes = plt.subplots(5, 1, figsize=(11, 15))

    for ax, name in zip(axes, ["A", "B", "C", "D", "E"]):

        data = generate_scenario(name, time, ego_position)

        ax.plot(time, data["speed"], label="Lead Vehicle Speed")
        ax.set_title(f"Scenario {name}")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Speed (m/s)")
        ax.grid(True)
        ax.legend()

    plt.tight_layout()
    plt.savefig("results/scenario_speeds.png", dpi=150)
    plt.show()

    # E senaryosunda mesafe değişimini göster
    data_e = generate_scenario("E", time, ego_position)
    gap = data_e["position"] - ego_position

    plt.figure(figsize=(11, 5))
    plt.plot(time, gap, label="Distance to Lead Vehicle")
    plt.axvline(p.cut_in_time, linestyle="--", label="Cut-in")
    plt.xlabel("Time (s)")
    plt.ylabel("Distance (m)")
    plt.title("Scenario E - Cut-in Distance")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig("results/scenario_e_distance.png", dpi=150)
    plt.show()

    print("Senaryo grafikleri oluşturuldu.")
