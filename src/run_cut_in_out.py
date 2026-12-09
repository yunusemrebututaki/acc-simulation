import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.traffic_manager import TrafficManager


def main():
    ego = Vehicle()
    controller = Controller()
    traffic = TrafficManager(ego_lane=1)

    vehicles = {
        "Vehicle_A": {
            "lane": 1,
            "position": 80.0,
            "speed": 30.0
        },
        "Vehicle_B": {
            "lane": 2,
            "position": 45.0,
            "speed": 30.0
        }
    }

    times = []
    ego_speeds = []
    gaps = []
    leader_ids = []
    events = []

    emergency_count = 0
    cut_in_done = False

    total_steps = int(60 / p.dt)

    for step in range(total_steps):
        current_time = step * p.dt

        # Update traffic positions.
        for vehicle in vehicles.values():
            vehicle["position"] += vehicle["speed"] * p.dt

        # Vehicle B cuts into the ego lane.
        if current_time >= 15.0 and not cut_in_done:
            vehicles["Vehicle_B"]["position"] = ego.position + 35.0
            vehicles["Vehicle_B"]["lane"] = 1
            cut_in_done = True

        # Vehicle B cuts out.
        if current_time >= 30.0:
            vehicles["Vehicle_B"]["lane"] = 2

        # Vehicle A cuts out.
        if current_time >= 40.0:
            vehicles["Vehicle_A"]["lane"] = 2

        result = traffic.update(ego.position, vehicles)

        if result["leader_id"] is not None:
            gap = result["gap"]
            leader_speed = result["speed"]

            emergency = controller.safety_control(
                gap, ego.speed, leader_speed
            )

            acceleration = (
                p.brake_emergency if emergency
                else controller.distance_control(
                    ego.speed, gap, leader_speed
                )
            )

            if emergency:
                emergency_count += 1

            ego.update(acceleration, emergency=emergency)

        else:
            gap = float("nan")
            acceleration = controller.speed_control(ego.speed)
            ego.update(acceleration)

        times.append(current_time)
        ego_speeds.append(ego.speed)
        gaps.append(gap)
        leader_ids.append(result["leader_id"])

        if result["event"] is not None:
            events.append((
                current_time,
                result["event"],
                result["leader_id"]
            ))

    print("CUT-IN / CUT-OUT ACC RESULTS")
    print("----------------------------")
    print(f"Final ego speed: {ego.speed:.2f} m/s")
    print(f"Emergency braking activations: {emergency_count}")
    print(f"Final leader: {traffic.current_leader}")

    print("\nTRAFFIC EVENTS")
    print("--------------")

    for event_time, event, leader in events:
        print(
            f"{event_time:.2f} s: {event}, "
            f"Leader = {leader}"
        )

    fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)

    axes[0].plot(times, ego_speeds, label="Ego Vehicle")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].set_title("ACC Response to Cut-in and Cut-out")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(times, gaps, label="Following Gap")
    axes[1].set_ylabel("Gap (m)")
    axes[1].grid(True)
    axes[1].legend()

    axes[2].step(
        times,
        [
            0 if leader is None else
            1 if leader == "Vehicle_A" else 2
            for leader in leader_ids
        ],
        where="post"
    )

    axes[2].set_yticks([0, 1, 2])
    axes[2].set_yticklabels(["No Leader", "Vehicle A", "Vehicle B"])
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Selected Leader")
    axes[2].grid(True)

    plt.tight_layout()
    plt.savefig("results/cut_in_out_acc.png", dpi=150)
    plt.show()

    print("\nGraph saved: results/cut_in_out_acc.png")


if __name__ == "__main__":
    main()
