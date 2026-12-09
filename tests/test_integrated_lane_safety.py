from src.road_network import RoadNetwork
from src.ego_lane_change import EgoLaneChangeController
from src.traffic_lane_change import TrafficLaneChangeManager
from src.controller import Controller
from src import parameters as p


def create_controller():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    controller = EgoLaneChangeController(
        road=road,
        decision_gap=20.0
    )

    controller.initialize(1)
    return controller


def test_safe_lane_change():
    controller = create_controller()

    vehicles = {
        "Current_Slow_Leader": {
            "position": 15.0,
            "speed": 12.0,
            "lane": 1
        },
        "Safe_Front": {
            "position": 80.0,
            "speed": 20.0,
            "lane": 0
        },
        "Safe_Rear": {
            "position": -50.0,
            "speed": 10.0,
            "lane": 0
        },
        "Unsafe_Front": {
            "position": 10.0,
            "speed": 15.0,
            "lane": 2
        }
    }

    result = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=15.0,
        dt=0.05,
        anticipated_speed=12.0
    )

    assert result["is_changing"]
    assert result["target_lane"] == 0


def test_unsafe_front_vehicle():
    controller = create_controller()

    vehicles = {
        "Current_Slow_Leader": {
            "position": 15.0,
            "speed": 12.0,
            "lane": 1
        },
        "Left_Front": {
            "position": 20.0,
            "speed": 10.0,
            "lane": 0
        },
        "Right_Front": {
            "position": 15.0,
            "speed": 10.0,
            "lane": 2
        }
    }

    result = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=15.0,
        dt=0.05,
        anticipated_speed=12.0
    )

    assert not result["is_changing"]


def test_fast_rear_vehicle():
    controller = create_controller()

    vehicles = {
        "Current_Slow_Leader": {
            "position": 15.0,
            "speed": 12.0,
            "lane": 1
        },
        "Fast_Rear": {
            "position": -15.0,
            "speed": 30.0,
            "lane": 0
        },
        "Right_Blocker": {
            "position": 10.0,
            "speed": 10.0,
            "lane": 2
        }
    }

    result = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=15.0,
        dt=0.05,
        anticipated_speed=12.0
    )

    assert not result["is_changing"]


def test_target_lane_protection():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    manager = TrafficLaneChangeManager(
        road=road,
        decision_gap=25.0
    )

    vehicles = {
        "Traffic": {
            "position": 0.0,
            "speed": 20.0,
            "lane": 2
        },
        "Slow_Leader": {
            "position": 10.0,
            "speed": 5.0,
            "lane": 2
        }
    }

    ego_vehicle = {
        "position": 5.0,
        "speed": 20.0,
        "lane": 2
    }

    events = manager.update(
        vehicles,
        dt=0.05,
        ego_vehicle=ego_vehicle,
        ego_target_lane=1
    )

    assert not any(
        event["vehicle_id"] == "Traffic"
        and event["event"] == "LANE_CHANGE_STARTED"
        and event["to_lane"] == 1
        for event in events
    )


def test_no_unnecessary_braking_after_lane_change():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    lane_controller = EgoLaneChangeController(
        road=road,
        decision_gap=20.0,
        lane_change_duration=3.0,
        lane_change_cooldown=0.1
    )

    lane_controller.initialize(1)

    controller = Controller()

    vehicles = {
        "Old_Slow_Leader": {
            "position": 15.0,
            "speed": 12.0,
            "lane": 1
        }
    }

    # Şerit değiştirme işlemini başlat.
    result = lane_controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=15.0,
        dt=0.05,
        anticipated_speed=12.0
    )

    assert result["is_changing"]
    assert result["target_lane"] == 0

    # Manevranın tamamlanmasını bekle.
    for _ in range(100):
        result = lane_controller.update(
            ego_position=0.0,
            ego_speed=20.0,
            vehicles=vehicles,
            leader_gap=15.0,
            dt=0.05,
            anticipated_speed=12.0
        )

        if not result["is_changing"]:
            break

    assert not result["is_changing"]
    assert result["lane"] == 0

    # Yeni şeritte lider aranmalı.
    control_lane = result["lane"]

    new_leader = None
    new_gap = float("inf")

    for vehicle_id, vehicle in vehicles.items():
        if vehicle["lane"] != control_lane:
            continue

        gap = vehicle["position"]

        if 0 < gap < new_gap:
            new_gap = gap
            new_leader = vehicle_id

    # Eski şeritteki araç artık lider olmamalı.
    assert new_leader is None

    # Ön açık olduğunda ACC hızlanma komutu üretmeli.
    command = controller.distance_control(
        current_speed=20.0,
        gap=200.0,
        lead_speed=p.set_speed
    )

    emergency = controller.safety_control(
        gap=200.0,
        ego_speed=20.0,
        lead_speed=p.set_speed
    )

    assert command > 0
    assert not emergency

    print(
        "[PASS] No unnecessary braking after lane change"
    )


def main():
    test_safe_lane_change()
    test_unsafe_front_vehicle()
    test_fast_rear_vehicle()
    test_target_lane_protection()
    test_no_unnecessary_braking_after_lane_change()

    print("\nALL INTEGRATED LANE SAFETY TESTS PASSED")


if __name__ == "__main__":
    main()