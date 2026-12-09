from src.road_network import RoadNetwork
from src.lane_changing import LaneChanging
from src.lane_keeping import LaneKeeping
from src.ego_lane_change import EgoLaneChangeController
from src.traffic_lane_change import TrafficLaneChangeManager
from src.traffic_collision_safety import TrafficCollisionSafety


def test_road_network():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    assert abs(road.road_width - 11.1) < 1e-9
    assert abs(road.get_lane_center(0) - 1.85) < 1e-9
    assert abs(road.get_lane_center(1) - 5.55) < 1e-9
    assert abs(road.get_lane_center(2) - 9.25) < 1e-9
    assert road.get_adjacent_lanes(1) == [0, 2]


def test_lane_change_completion():
    road = RoadNetwork()
    changer = LaneChanging(road, lane_change_duration=3.0)

    changer.initialize(1)

    accepted = changer.request_lane_change(2)
    assert accepted

    for _ in range(60):
        changer.update(0.05)

    assert changer.current_lane == 2
    assert not changer.is_changing
    assert abs(changer.current_y - road.get_lane_center(2)) < 0.001


def test_unsafe_lane_change_rejected():
    road = RoadNetwork()
    changer = LaneChanging(road)
    changer.initialize(1)

    traffic = {
        "Front": {
            "position": 8.0,
            "speed": 10.0,
            "lane": 2
        }
    }

    accepted = changer.request_lane_change(
        target_lane=2,
        ego_position=0.0,
        vehicles=traffic,
        ego_speed=20.0
    )

    assert not accepted


def test_lane_keeping():
    road = RoadNetwork()
    controller = LaneKeeping(road)

    position = 6.0

    for _ in range(100):
        result = controller.update(position, 1, 0.05)
        position = result["lateral_position"]

    assert abs(position - road.get_lane_center(1)) < 0.01


def test_relative_speed_safety():
    road = RoadNetwork()
    changer = LaneChanging(
        road=road,
        lane_change_duration=3.0,
        min_front_gap=15.0,
        min_rear_gap=10.0,
        safety_buffer=1.0
    )

    changer.initialize(2)

    fast_rear = {
        "Rear": {
            "position": 0.0,
            "speed": 20.0,
            "lane": 1
        }
    }

    accepted = changer.request_lane_change(
        target_lane=1,
        ego_position=25.0,
        vehicles=fast_rear,
        ego_speed=15.0
    )

    assert not accepted


def test_ego_safe_lane_change():
    road = RoadNetwork()
    controller = EgoLaneChangeController(
        road=road,
        decision_gap=20.0
    )
    controller.initialize(1)

    vehicles = {
        "Leader": {
            "position": 15.0,
            "speed": 12.0,
            "lane": 1
        },
        "Target_Front": {
            "position": 80.0,
            "speed": 20.0,
            "lane": 0
        },
        "Target_Rear": {
            "position": -50.0,
            "speed": 10.0,
            "lane": 0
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
    assert result["target_lane"] in (0, 2)


def test_ego_rejects_fast_rear_vehicle():
    road = RoadNetwork()
    controller = EgoLaneChangeController(
        road=road,
        decision_gap=20.0
    )
    controller.initialize(1)

    vehicles = {
        "Leader": {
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


def test_traffic_collision_avoidance():
    safety = TrafficCollisionSafety()

    vehicles = {
        "Front": {
            "position": 50.0,
            "speed": 10.0,
            "lane": 1
        },
        "Rear": {
            "position": 30.0,
            "speed": 25.0,
            "lane": 1
        },
        "Other_Lane": {
            "position": 30.0,
            "speed": 25.0,
            "lane": 0
        }
    }

    events = safety.update(vehicles, 0.05)

    assert len(events) > 0
    assert vehicles["Rear"]["speed"] < 25.0
    assert vehicles["Other_Lane"]["speed"] == 25.0
    assert len(safety.check_collisions(vehicles)) == 0


def test_physical_collision_detection():
    safety = TrafficCollisionSafety()

    vehicles = {
        "Front": {
            "position": 103.0,
            "speed": 10.0,
            "lane": 1
        },
        "Rear": {
            "position": 100.0,
            "speed": 10.0,
            "lane": 1
        },
        "Other_Lane": {
            "position": 100.0,
            "speed": 10.0,
            "lane": 0
        }
    }

    collisions = safety.check_collisions(vehicles)

    assert len(collisions) == 1
    assert collisions[0]["front_vehicle"] == "Front"
    assert collisions[0]["rear_vehicle"] == "Rear"


def test_traffic_lane_change_manager():
    road = RoadNetwork()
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

    ego = {
        "position": 5.0,
        "speed": 20.0,
        "lane": 2
    }

    events = manager.update(
        vehicles,
        dt=0.05,
        ego_vehicle=ego,
        ego_target_lane=1
    )

    unsafe_change = any(
        event.get("vehicle_id") == "Traffic"
        and event.get("event") == "LANE_CHANGE_STARTED"
        and event.get("to_lane") == 1
        for event in events
    )

    assert not unsafe_change


