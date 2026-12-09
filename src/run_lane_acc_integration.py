from src.road_network import RoadNetwork
from src.lane_keeping import LaneKeeping
from src.vehicle_model import Vehicle
from src.controller import Controller
from src import parameters as p


road = RoadNetwork(lane_count=3, lane_width=3.7)

ego = Vehicle(
    position=0.0,
    speed=p.ego_initial_speed
)

controller = Controller()
lane_controller = LaneKeeping(road)

target_lane = 1
lateral_position = 6.0

lead_position = 60.0
lead_speed = 22.0

dt = p.dt
simulation_time = 20.0
steps = int(simulation_time / dt)

gaps = []
ego_speeds = []
lateral_errors = []
emergency_events = []

collision = False

print("REAL ACC + LANE KEEPING INTEGRATION TEST")
print("----------------------------------------")

for step in range(steps):
    time = step * dt

    gap = lead_position - ego.position

    emergency = controller.safety_control(
        gap,
        ego.speed,
        lead_speed
    )

    command = controller.distance_control(
        ego.speed,
        gap,
        lead_speed
    )

    if emergency:
        command = p.brake_emergency

    ego_result = ego.update(
        command,
        emergency=emergency
    )

    lead_position += lead_speed * dt

    lane_result = lane_controller.update(
        lateral_position,
        target_lane,
        dt
    )

    lateral_position = lane_result["lateral_position"]

    if gap <= 0:
        collision = True

    gaps.append(gap)
    ego_speeds.append(ego.speed)
    lateral_errors.append(abs(lane_result["error"]))
    emergency_events.append(emergency)

    if step % 40 == 0:
        print(
            f"Time: {time:.1f} s | "
            f"Ego speed: {ego.speed:.2f} m/s | "
            f"Lead speed: {lead_speed:.2f} m/s | "
            f"Gap: {gap:.2f} m | "
            f"Lateral error: {abs(lane_result['error']):.3f} m"
        )

print("\nFINAL RESULTS")
print("-------------")
print(f"Collision: {collision}")
print(f"Minimum following gap: {min(gaps):.2f} m")
print(f"Final ego speed: {ego_speeds[-1]:.2f} m/s")
print(f"Final lead speed: {lead_speed:.2f} m/s")
print(f"Emergency braking activated: {any(emergency_events)}")
print(f"Emergency braking activations: {sum(emergency_events)}")
print(f"Target lane: {target_lane}")
print(f"Final lateral position: {lateral_position:.3f} m")
print(f"Final lateral error: {lateral_errors[-1]:.3f} m")
