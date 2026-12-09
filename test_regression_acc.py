import os
import io
import importlib
from contextlib import redirect_stdout, redirect_stderr

os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"

import src.realtime_simulation as simulation
import src.run_collision_stress_test as stress
from src.road_network import RoadNetwork
from src.ego_lane_change import EgoLaneChangeController
from src.traffic_collision_safety import TrafficCollisionSafety
from src.sensor_manager import SensorSafetyManager


def test_lane_change_blocks_lateral_overlap_and_allows_safe_path():
    road = RoadNetwork(lane_count=3, lane_width=3.7)
    controller = EgoLaneChangeController(road=road, decision_gap=25.0)
    controller.initialize(1)

    # Hem sol (0) hem sag (2) seritlerde engel/yanal ortusme varken manevra baslamamali.
    blocking_vehicles = {
        "Slow_Leader": {
            "position": 18.0,
            "speed": 12.0,
            "lane": 1,
            "lateral_position": road.get_lane_center(1),
        },
        "Lateral_Overlap_Left": {
            "position": 12.0,
            "speed": 14.0,
            "lane": 0,
            "lateral_position": road.get_lane_center(0) + 1.8,
        },
        "Right_Blocker": {
            "position": 14.0,
            "speed": 11.0,
            "lane": 2,
            "lateral_position": road.get_lane_center(2),
        },
    }
    res_blocked = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=blocking_vehicles,
        leader_gap=18.0,
        dt=0.05,
        anticipated_speed=12.0,
    )
    assert not res_blocked["is_changing"]

    # Sol serit (0) acik ve sag serit (2) yavas oldugunda manevra 0. seride baslamali.
    clear_vehicles = {
        "Slow_Leader": {
            "position": 18.0,
            "speed": 12.0,
            "lane": 1,
            "lateral_position": road.get_lane_center(1),
        },
        "Clear_Front": {
            "position": 95.0,
            "speed": 22.0,
            "lane": 0,
            "lateral_position": road.get_lane_center(0),
        },
        "Right_Slow": {
            "position": 20.0,
            "speed": 12.0,
            "lane": 2,
            "lateral_position": road.get_lane_center(2),
        },
    }
    res_safe = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=clear_vehicles,
        leader_gap=18.0,
        dt=0.05,
        anticipated_speed=12.0,
    )
    assert res_safe["is_changing"]
    assert res_safe["target_lane"] == 0

    # TrafficCollisionSafety mekanizmasi aktif ve cakismayi yakalayabilir durumda olmali.
    safety = TrafficCollisionSafety(
        min_gap=8.0,
        max_braking=8.0,
        lane_width=road.lane_width,
    )
    collisions = safety.check_collisions({
        "A": {
            "position": 20.0,
            "speed": 10.0,
            "lane": 1,
            "lateral_position": road.get_lane_center(1),
        },
        "B": {
            "position": 22.0,
            "speed": 10.0,
            "lane": 1,
            "lateral_position": road.get_lane_center(1),
        },
    })
    assert len(collisions) == 1


def test_stress_seeds_606_909_1001_and_all_seeds_collision_free():
    for seed in [606, 909, 1001]:
        res = stress.run_scenario(seed)
        assert not res["collision"], f"Seed {seed} had unexpected collision"
        assert res["collision_pairs"] == 0, f"Seed {seed} had non-zero collision pairs"


def test_integrated_simulation_regression_100s():
    m = importlib.reload(simulation)
    total_steps = int(m.p.simulation_time / m.p.dt)
    assert total_steps == 2000

    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        for _ in range(total_steps):
            m.update_simulation()
        m.logger.close(m.simulation_time, m.ego, m.ego_lane, m.collision)

    assert m.logger.sample_count == 2000
    assert not m.collision
    assert m.global_collision_count == 0
    assert m.lane_change_count >= 1

    ego_cab_events = [
        item["event"]
        for item in m.logger.events
        if item.get("event", {}).get("vehicle_id") == "__EGO__"
        and item.get("event", {}).get("event") == "COLLISION_AVOIDANCE_BRAKING"
    ]
    assert len(ego_cab_events) == 0

    # Sensor fail-safe davranisi dogrulamasi
    mgr = SensorSafetyManager(hold_duration=0.5, fail_safe_acceleration=-2.0)
    assert mgr.update({"distance": 30.0, "relative_speed": -1.0}, 0.0)["state"] == "NORMAL"
    assert mgr.update(None, 0.1)["state"] == "DEGRADED"
    assert mgr.update(None, 0.7)["state"] == "FAILSAFE"
