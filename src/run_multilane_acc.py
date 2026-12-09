from src.road_network import RoadNetwork
from src.traffic_manager import TrafficManager
from src.traffic_lane_change import TrafficLaneChangeManager
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.lane_keeping import LaneKeeping
from src import parameters as p


road = RoadNetwork(lane_count=3, lane_width=3.7)

ego = Vehicle(position=0.0, speed=20.0)
ego_lane = 1

# Ego aracının yanal başlangıç konumu
ego_lateral_position = 6.0

controller = Controller()
lane_keeping = LaneKeeping(road=road)

traffic_manager = TrafficManager(ego_lane=ego_lane)

lane_change_manager = TrafficLaneChangeManager(
    road=road,
    lane_change_duration=3.0,
    decision_gap=25.0,
    min_front_gap=15.0,
    min_rear_gap=10.0,
    safety_buffer=1.0
)

vehicles = {
    "Vehicle_A": {
        "position": 45.0,
        "speed": 18.0,
        "lane": 1
    },
    "Vehicle_B": {
        "position": 25.0,
        "speed": 15.0,
        "lane": 1
    },
    "Vehicle_C": {
        "position": 90.0,
        "speed": 24.0,
        "lane": 0
    },
    "Vehicle_D": {
        "position": 45.0,
        "speed": 22.0,
        "lane": 2
    }
}

dt = p.dt
simulation_time = 30.0
steps = int(simulation_time / dt)

gaps = []
lane_change_events = []
leader_events = []
lateral_errors = []

collision = False
emergency_activations = 0

print("MULTI-LANE ACC + LANE KEEPING TEST")
print("----------------------------------")

for step in range(steps):
    time = step * dt

    # Trafik araçlarının boylamsal hareketi
    for vehicle in vehicles.values():
        vehicle["position"] += vehicle["speed"] * dt

    # Ego aracının şerit takip kontrolü
    lane_result = lane_keeping.update(
        ego_lateral_position,
        ego_lane,
        dt
    )

    ego_lateral_position = lane_result["lateral_position"]
    lateral_errors.append(abs(lane_result["error"]))

    # Ego aracını trafik güvenlik kontrolüne dahil et
    ego_safety_data = {
        "position": ego.position,
        "speed": ego.speed,
        "lane": ego_lane
    }

    # Trafik araçlarının güvenli şerit değiştirmesi
    events = lane_change_manager.update(
        vehicles,
        dt,
        ego_vehicle=ego_safety_data
    )

    for event in events:
        lane_change_events.append(event)
        print(f"Time {time:.2f} s | Lane event: {event}")

    # Ego aracının önündeki lideri belirle
    traffic = traffic_manager.update(
        ego.position,
        vehicles
    )

    if traffic["event"] is not None:
        leader_events.append({
            "time": time,
            "leader_id": traffic["leader_id"],
            "event": traffic["event"]
        })

    if traffic["leader_id"] is None:
        gap = float("inf")
        lead_speed = ego.speed
        command = controller.speed_control(ego.speed)
        emergency = False

    else:
        gap = traffic["gap"]
        lead_speed = traffic["speed"]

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
            emergency_activations += 1

        gaps.append(gap)

        if gap <= 0:
            collision = True

    # Ego aracının boylamsal hareketi
    ego.update(command, emergency=emergency)

    if step % 100 == 0:
        gap_text = (
            "No leader"
            if gap == float("inf")
            else f"{gap:.2f} m"
        )

        print(
            f"Time {time:.1f} s | "
            f"Speed {ego.speed:.2f} m/s | "
            f"Gap {gap_text} | "
            f"Lateral position {ego_lateral_position:.3f} m | "
            f"Lane error {lane_result['error']:.3f} m"
        )


print("\nFINAL RESULTS")
print("-------------")

print(f"Collision: {collision}")
print(f"Final ego speed: {ego.speed:.2f} m/s")
print(f"Ego final position: {ego.position:.2f} m")
print(f"Ego lane: {ego_lane}")
print(f"Final lateral position: {ego_lateral_position:.3f} m")
print(f"Target lane center: {road.get_lane_center(ego_lane):.3f} m")

if gaps:
    print(f"Minimum following gap: {min(gaps):.2f} m")
else:
    print("Minimum following gap: No leader detected")

print(f"Lane change events: {len(lane_change_events)}")
print(f"Leader events: {len(leader_events)}")
print(f"Emergency braking activations: {emergency_activations}")

print(f"Maximum lateral error: {max(lateral_errors):.3f} m")
print(f"Final lateral error: {lateral_errors[-1]:.3f} m")

print("\nFINAL TRAFFIC STATES")
print("--------------------")

for vehicle_id, vehicle in vehicles.items():
    print(
        f"{vehicle_id}: "
        f"Lane {vehicle['lane']}, "
        f"Position {vehicle['position']:.2f} m, "
        f"Speed {vehicle['speed']:.2f} m/s"
    )
