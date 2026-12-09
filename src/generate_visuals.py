import os
import io
import importlib
from contextlib import redirect_stdout, redirect_stderr
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Rectangle

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.scenarios import generate_scenario
from src.sensor_manager import SensorSafetyManager


def simulate():

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    lead_data = generate_scenario("E", time)

    lead_speed = np.asarray(lead_data["speed"])
    lead_position = np.asarray(lead_data["position"])

    vehicle = Vehicle()
    controller = Controller()

    ego_positions = []
    ego_speeds = []
    ego_accelerations = []
    gaps = []
    target_gaps = []

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        if i < cut_in_index:
            current_lead_position = lead_position[i]

        elif i == cut_in_index:
            current_lead_position = vehicle.position + p.cut_in_gap

        else:
            current_lead_position += lead_speed[i - 1] * p.dt

        gap = current_lead_position - vehicle.position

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

        ego_positions.append(result["position"])
        ego_speeds.append(result["speed"])
        ego_accelerations.append(result["acceleration"])
        gaps.append(gap)
        target_gaps.append(
            p.standstill_gap + p.time_gap * result["speed"]
        )

    return (
        time,
        np.asarray(ego_positions),
        np.asarray(ego_speeds),
        np.asarray(ego_accelerations),
        np.asarray(gaps),
        np.asarray(target_gaps)
    )


def create_overview(data):

    time, _, ego_speed, _, gaps, target_gaps = data

    fig, axes = plt.subplots(2, 1, figsize=(11, 7))

    axes[0].plot(time, ego_speed, label="Ego Vehicle")
    axes[0].plot(time, np.where(
        time < p.cut_in_time,
        p.lead_initial_speed,
        p.cut_in_speed
    ), "--", label="Lead Vehicle")

    axes[0].set_title("ACC Speed Response - Scenario E")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(time, gaps, label="Actual Gap")
    axes[1].plot(time, target_gaps, "--", label="Target Gap")

    axes[1].set_title("Distance Keeping Performance")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Distance (m)")
    axes[1].grid(True)
    axes[1].legend()

    plt.tight_layout()
    plt.savefig(
        "results/acc_overview.png",
        dpi=180,
        bbox_inches="tight"
    )
    plt.close(fig)


def create_kinematics_and_jerk(data):

    time, ego_pos, ego_speed, ego_acc, gaps, target_gaps = data
    jerk = np.gradient(ego_acc, time)

    fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True)

    axes[0].plot(time, ego_speed, label="Ego Speed (m/s)")
    axes[0].plot(time, ego_pos / max(1.0, np.max(ego_pos)) * max(1.0, np.max(ego_speed)), "--", alpha=0.75, label="Normalized Position")
    axes[0].set_ylabel("Speed / Norm. Pos")
    axes[0].set_title("Ego Kinematics, Following Gap, Acceleration and Jerk")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(time, gaps, label="Actual Gap (m)")
    axes[1].plot(time, target_gaps, "--", label="Target Gap (m)")
    axes[1].set_ylabel("Gap (m)")
    axes[1].grid(True)
    axes[1].legend()

    axes[2].plot(time, ego_acc, color="tab:orange", label="Ego Accel (m/s^2)")
    axes[2].set_ylabel("Accel (m/s^2)")
    axes[2].grid(True)
    axes[2].legend()

    axes[3].plot(time, jerk, color="tab:red", label="Jerk (m/s^3)")
    axes[3].set_xlabel("Time (s)")
    axes[3].set_ylabel("Jerk (m/s^3)")
    axes[3].grid(True)
    axes[3].legend()

    plt.tight_layout()
    plt.savefig(
        "results/acc_kinematics_jerk.png",
        dpi=180,
        bbox_inches="tight"
    )
    plt.close(fig)


def create_lanes_and_sensor_failsafe():

    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
    import src.realtime_simulation as sim_mod

    sim = importlib.reload(sim_mod)
    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        steps = int(sim.p.simulation_time / sim.p.dt)
        for _ in range(steps):
            sim.update_simulation()
        sim.logger.close(sim.simulation_time, sim.ego, sim.ego_lane, sim.collision)

    t_vals = np.arange(len(sim.logger.events), dtype=float)
    lanes = []
    cur_lane = 1.0
    for _ in range(len(sim.logger.events)):
        lanes.append(cur_lane)

    mgr = SensorSafetyManager(hold_duration=0.5, fail_safe_acceleration=-2.0)
    state_map = {"NORMAL": 0, "DEGRADED": 1, "FAILSAFE": 2}
    s_times = np.arange(0.0, 4.0, 0.05)
    s_states = []
    for t in s_times:
        if 1.0 <= t < 2.2:
            out = mgr.update(None, 0.05)
        else:
            out = mgr.update({"distance": 35.0, "relative_speed": -0.5}, 0.05)
        s_states.append(state_map[out["state"]])

    fig, axes = plt.subplots(2, 1, figsize=(11, 6))

    axes[0].step(
        range(len(sim.logger.events)),
        [ev["time"] for ev in sim.logger.events],
        where="post",
        label="Logged Safety/Lane Event Time (s)"
    )
    axes[0].set_title(f"Simulation Events (Total: {len(sim.logger.events)}, Collisions: {int(sim.collision)})")
    axes[0].set_ylabel("Event Time (s)")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].step(s_times, s_states, where="post", color="tab:green", label="Sensor State (0=NORMAL, 1=DEGRADED, 2=FAILSAFE)")
    axes[1].axvspan(1.0, 2.2, color="salmon", alpha=0.2, label="Sensor Dropout Window")
    axes[1].set_yticks([0, 1, 2])
    axes[1].set_yticklabels(["NORMAL", "DEGRADED", "FAILSAFE"])
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Sensor State")
    axes[1].set_title("Sensor Outage, Fail-Safe Hold and Recovery")
    axes[1].grid(True)
    axes[1].legend()

    plt.tight_layout()
    plt.savefig(
        "results/acc_lanes_and_sensor_failsafe.png",
        dpi=180,
        bbox_inches="tight"
    )
    plt.close(fig)


def create_animation(data):

    time, _, ego_speed, ego_acceleration, gaps, _ = data

    frame_indices = np.arange(0, len(time), 10)

    fig, ax = plt.subplots(figsize=(9, 4))

    ax.set_xlim(-15, 85)
    ax.set_ylim(-2, 8)
    ax.set_yticks([])
    ax.set_xlabel("Distance relative to ego vehicle (m)")
    ax.set_title("Adaptive Cruise Control - Cut-in Scenario")

    ax.axhspan(0, 6, alpha=0.12)
    ax.axhline(0, linewidth=2)
    ax.axhline(6, linewidth=2)

    for x in np.arange(-15, 86, 10):
        ax.plot([x, x + 5], [3, 3], linestyle="--", linewidth=1)

    ego_car = Rectangle(
        (-2.5, 0.8), 5, 2.4,
        linewidth=1.5,
        edgecolor="black",
        facecolor="royalblue"
    )

    lead_car = Rectangle(
        (10, 0.8), 5, 2.4,
        linewidth=1.5,
        edgecolor="black",
        facecolor="orange"
    )

    ax.add_patch(ego_car)
    ax.add_patch(lead_car)

    ego_label = ax.text(-2.5, 3.6, "EGO", ha="center")
    lead_label = ax.text(12.5, 3.6, "LEAD", ha="center")

    info = ax.text(
        0.02, 0.95, "",
        transform=ax.transAxes,
        verticalalignment="top"
    )

    def update(frame_number):

        i = frame_indices[frame_number]

        gap = gaps[i]
        braking = ego_acceleration[i] < -0.1

        ego_car.set_facecolor(
            "red" if braking else "royalblue"
        )

        lead_car.set_x(gap - 2.5)

        ego_label.set_position((0, 3.6))
        lead_label.set_position((gap, 3.6))

        info.set_text(
            f"Time: {time[i]:.1f} s    "
            f"Ego speed: {ego_speed[i]:.1f} m/s    "
            f"Gap: {gap:.1f} m"
        )

        return ego_car, lead_car, ego_label, lead_label, info

    animation = FuncAnimation(
        fig,
        update,
        frames=len(frame_indices),
        interval=60,
        blit=True
    )

    animation.save(
        "results/acc_animation.gif",
        writer=PillowWriter(fps=15),
        dpi=75
    )

    plt.close(fig)


if __name__ == "__main__":

    os.makedirs("results", exist_ok=True)

    print("Simulating scenario E...")

    simulation_data = simulate()

    print("Creating overview graph...")
    create_overview(simulation_data)

    print("Creating kinematics and jerk graph...")
    create_kinematics_and_jerk(simulation_data)

    print("Creating lanes and sensor failsafe graph...")
    create_lanes_and_sensor_failsafe()

    print("Creating vehicle animation...")
    create_animation(simulation_data)

    gif_size = os.path.getsize(
        "results/acc_animation.gif"
    ) / (1024 * 1024)

    print("\nVISUALS CREATED")
    print("Overview: results/acc_overview.png")
    print("Kinematics & Jerk: results/acc_kinematics_jerk.png")
    print("Lanes & Sensor Fail-Safe: results/acc_lanes_and_sensor_failsafe.png")
    print(f"Animation: results/acc_animation.gif")
    print(f"GIF size: {gif_size:.2f} MB")

    if gif_size > 5:
        print("WARNING: GIF is larger than 5 MB.")
    else:
        print("GIF size is under 5 MB.")
