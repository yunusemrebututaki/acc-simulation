import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.scenarios import generate_scenario
from src.controller import Controller


def run_simulation(scenario_name):

    vehicle = Vehicle()
    controller = Controller()

    time = np.arange(0, p.simulation_time + p.dt, p.dt)
    lead_data = generate_scenario(scenario_name, time)

    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    gaps = []
    ego_speeds = []

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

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
            gap, vehicle.speed, lead_speed[i]
        )

        command = controller.distance_control(
            vehicle.speed, gap, lead_speed[i]
        )

        if emergency:
            command = p.brake_emergency

        result = vehicle.update(command, emergency=emergency)

        gaps.append(gap)
        ego_speeds.append(result["speed"])

    return time, np.array(gaps), np.array(ego_speeds)


# 1. Takip süresi deneyi
time_gaps = [1.0, 1.5, 2.5]
time_gap_results = {}

plt.figure(figsize=(11, 6))

for value in time_gaps:

    p.time_gap = value
    time, gaps, _ = run_simulation("B")

    time_gap_results[value] = np.min(gaps)

    plt.plot(time, gaps, label=f"Time Gap = {value} s")

plt.title("Effect of Time Gap - Scenario B")
plt.xlabel("Time (s)")
plt.ylabel("Following Distance (m)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("results/experiment_time_gap.png", dpi=150)
plt.close()


# 2. Kontrolcü kazançları deneyi
base_k_gap = 0.25
base_k_speed_diff = 0.8

gain_levels = {
    "Low": 0.5,
    "Medium": 1.0,
    "High": 1.5
}

gain_results = {}

plt.figure(figsize=(11, 6))

for name, multiplier in gain_levels.items():

    p.k_gap = base_k_gap * multiplier
    p.k_speed_diff = base_k_speed_diff * multiplier

    time, gaps, _ = run_simulation("B")

    gain_results[name] = np.min(gaps)

    plt.plot(time, gaps, label=f"{name} Gains")

plt.title("Effect of Controller Gains - Scenario B")
plt.xlabel("Time (s)")
plt.ylabel("Following Distance (m)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("results/experiment_controller_gains.png", dpi=150)
plt.close()


# 3. Motor gecikmesi deneyi
engine_lags = [0.2, 0.4, 1.0]
engine_results = {}

plt.figure(figsize=(11, 6))

for value in engine_lags:

    p.engine_lag = value
    time, gaps, _ = run_simulation("C")

    engine_results[value] = np.min(gaps)

    plt.plot(time, gaps, label=f"Engine Lag = {value} s")

plt.title("Effect of Engine Lag - Scenario C")
plt.xlabel("Time (s)")
plt.ylabel("Following Distance (m)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("results/experiment_engine_lag.png", dpi=150)
plt.close()


# Orijinal parametreleri geri yükle
p.time_gap = 1.5
p.k_gap = base_k_gap
p.k_speed_diff = base_k_speed_diff
p.engine_lag = 0.4


# Sonuç tablosu
lines = ["PARAMETER EXPERIMENT RESULTS", ""]

lines.append("1. Time Gap - Scenario B")
for value, result in time_gap_results.items():
    lines.append(f"Time Gap {value:.1f} s: Minimum Gap = {result:.2f} m")

lines.append("")
lines.append("2. Controller Gains - Scenario B")
for name, result in gain_results.items():
    lines.append(f"{name} Gains: Minimum Gap = {result:.2f} m")

lines.append("")
lines.append("3. Engine Lag - Scenario C")
for value, result in engine_results.items():
    lines.append(f"Engine Lag {value:.1f} s: Minimum Gap = {result:.2f} m")

table = "\n".join(lines)

with open("results/parameter_experiments.txt", "w", encoding="utf-8") as file:
    file.write(table)

print(table)
print("\nAll experiment graphs and results have been saved.")
print("Original parameters restored.")
