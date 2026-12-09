import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.road_network import RoadNetwork
from src.traffic_scenario import create_traffic_scenario
from src.ego_lane_change import EgoLaneChangeController
from src.traffic_lane_change import TrafficLaneChangeManager
from src.emergency_scenario import EmergencyScenario

from src.adaptive_controller import AdaptiveController
from src.sensor import RadarSensor
from src.sensor_manager import SensorSafetyManager
from src.kalman import KalmanFilter
from src.sensor_fusion import SensorFusion


# ---------------------------------------------------------
# SIMULATION SETTINGS
# ---------------------------------------------------------

SIMULATION_TIME = 100.0
DT = p.dt

SENSOR_OUTAGE_START = 45.0
SENSOR_OUTAGE_END = 50.0

CUT_IN_TIME = 30.0
CUT_OUT_TIME = 40.0

EMERGENCY_TTC_LIMIT = 2.0
EMERGENCY_GAP_LIMIT = 20.0
LEADER_BRAKING_TTC_LIMIT = 4.0

RESULTS_DIR = Path("results")
RESULTS_DIR.mkdir(exist_ok=True)

CSV_PATH = RESULTS_DIR / "full_simulation_log.csv"
SUMMARY_PATH = RESULTS_DIR / "full_simulation_summary.txt"
PLOT_PATH = RESULTS_DIR / "full_simulation_results.png"


# ---------------------------------------------------------
# HELPER FUNCTIONS
# ---------------------------------------------------------

def find_leader(ego_position, lane, vehicles):

    leader_id = None
    leader = None
    minimum_gap = float("inf")

    for vehicle_id, vehicle in vehicles.items():

        if vehicle["lane"] != lane:
            continue

        gap = vehicle["position"] - ego_position

        if 0 < gap < minimum_gap:
            minimum_gap = gap
            leader_id = vehicle_id
            leader = vehicle

    return leader_id, leader, minimum_gap


def normalize_events(events):

    if events is None:
        return []

    if isinstance(events, list):
        return events

    if isinstance(events, dict):
        return [events]

    return []


def get_cut_in_vehicle(traffic, ego_lane):

    candidates = [
        (vehicle_id, vehicle)
        for vehicle_id, vehicle in traffic.items()
        if vehicle["lane"] != ego_lane
        and vehicle["position"] > 0
    ]

    if not candidates:
        return None

    candidates.sort(
        key=lambda item: abs(item[1]["position"])
    )

    return candidates[0][0]


def calculate_ttc(gap, ego_speed, lead_speed):

    closing_speed = ego_speed - lead_speed

    if gap <= 0:
        return 0.0

    if closing_speed <= 0:
        return float("inf")

    return gap / closing_speed


def determine_emergency(
    gap,
    ego_speed,
    lead_speed,
    leader_braking
):

    ttc = calculate_ttc(
        gap,
        ego_speed,
        lead_speed
    )

    closing_speed = ego_speed - lead_speed

    emergency = False
    reason = "NONE"

    if gap <= 0:
        emergency = True
        reason = "NON_POSITIVE_GAP"

    elif (
        ttc <= EMERGENCY_TTC_LIMIT
        and gap <= EMERGENCY_GAP_LIMIT
        and closing_speed > 0
    ):
        emergency = True
        reason = "CRITICAL_TTC"

    elif (
        leader_braking
        and ttc <= LEADER_BRAKING_TTC_LIMIT
        and gap <= EMERGENCY_GAP_LIMIT
        and closing_speed > 0
    ):
        emergency = True
        reason = "BRAKING_LEADER_CRITICAL_TTC"

    return emergency, ttc, reason


def get_event_value(event, key, default=""):

    value = event.get(key, default)

    if value is None:
        return default

    return value


# ---------------------------------------------------------
# MAIN SIMULATION
# ---------------------------------------------------------

def run_simulation():

    print("\nFULL ACC SIMULATION STARTED")
    print("=" * 60)

    # 1. Road and ego vehicle

    road = RoadNetwork(
        lane_count=3,
        lane_width=3.7
    )

    ego = Vehicle(
        position=p.ego_initial_position,
        speed=p.ego_initial_speed
    )

    ego_lane = 1
    ego_lateral = road.get_lane_center(ego_lane)

    # 2. Controllers

    adaptive_controller = AdaptiveController(
        base_time_gap=1.5,
        min_time_gap=1.2,
        max_time_gap=2.5,
        closing_speed_factor=0.1
    )

    ego_lane_controller = EgoLaneChangeController(
        road=road,
        decision_gap=45.0,
        lane_change_duration=3.0,
        min_front_gap=15.0,
        min_rear_gap=10.0,
        safety_buffer=2.0,
        lane_change_cooldown=5.0
    )

    ego_lane_controller.initialize(ego_lane)

    traffic_manager = TrafficLaneChangeManager(
        road=road,
        decision_gap=25.0
    )

    emergency_scenario = EmergencyScenario(
        max_trigger_gap=70.0
    )

    # 3. Sensor systems

    radar = RadarSensor(
        delay_seconds=0.2,
        dropout_probability=0.05,
        seed=42
    )

    sensor_manager = SensorSafetyManager(
        hold_duration=0.5,
        fail_safe_acceleration=-2.0
    )

    kalman_filter = KalmanFilter()
    sensor_fusion = SensorFusion()

    # 4. Traffic initialization

    traffic = create_traffic_scenario(road)

    simulation_steps = int(SIMULATION_TIME / DT)

    records = []

    minimum_gap = float("inf")
    collision_pairs = set()

    lane_change_count = 0
    emergency_event_count = 0
    ego_emergency_count = 0
    ego_braking_responses = 0

    ego_collision_braking_count = 0

    cut_in_count = 0
    cut_out_count = 0

    sensor_state_counts = {
        "STARTUP": 0,
        "NORMAL": 0,
        "DEGRADED": 0,
        "RECOVERING": 0,
        "FAILSAFE": 0
    }

    previous_emergency = False
    previous_leader_braking_response = False

    cut_in_vehicle_id = None
    cut_in_done = False
    cut_out_done = False

    kalman_estimate = None
    fusion_estimate = None

    # 5. Simulation loop

    for step in range(simulation_steps):

        current_time = step * DT

        # 5.1 Save previous traffic speeds

        previous_traffic_speeds = {
            vehicle_id: vehicle["speed"]
            for vehicle_id, vehicle in traffic.items()
        }

        # 5.2 Move traffic vehicles

        for vehicle in traffic.values():
            vehicle["position"] += vehicle["speed"] * DT

        # 5.3 Find current lane leader

        source_leader_id, source_leader, source_gap = find_leader(
            ego.position,
            ego_lane,
            traffic
        )

        if source_leader is None:
            source_gap = 200.0
            source_speed = p.set_speed
        else:
            source_speed = source_leader["speed"]

        # 5.4 Emergency braking scenarios

        emergency_events = normalize_events(
            emergency_scenario.update(
                current_time,
                traffic,
                DT,
                ego_position=ego.position,
                ego_lane=ego_lane
            )
        )

        emergency_event_count += sum(
            1
            for event in emergency_events
            if event.get("event") == "SUDDEN_BRAKING_STARTED"
        )

        source_leader_braking = (
            source_leader_id is not None
            and emergency_scenario.is_braking(source_leader_id)
        )

        # 5.5 Cut-in scenario

        if current_time >= CUT_IN_TIME and not cut_in_done:

            cut_in_vehicle_id = get_cut_in_vehicle(
                traffic,
                ego_lane
            )

            if cut_in_vehicle_id is not None:

                cut_in_vehicle = traffic[cut_in_vehicle_id]

                cut_in_vehicle["position"] = ego.position + 35.0
                cut_in_vehicle["speed"] = 20.0
                cut_in_vehicle["lane"] = ego_lane
                cut_in_vehicle["lateral_position"] = (
                    road.get_lane_center(ego_lane)
                )

                cut_in_done = True
                cut_in_count += 1

                print(
                    f"[{current_time:.2f}s] CUT-IN: "
                    f"{cut_in_vehicle_id}"
                )

        # 5.6 Cut-out scenario

        if (
            current_time >= CUT_OUT_TIME
            and cut_in_done
            and not cut_out_done
            and cut_in_vehicle_id is not None
        ):

            cut_out_vehicle = traffic[cut_in_vehicle_id]

            possible_lanes = road.get_adjacent_lanes(
                cut_out_vehicle["lane"]
            )

            if possible_lanes:

                target_lane = possible_lanes[0]

                cut_out_vehicle["lane"] = target_lane
                cut_out_vehicle["lateral_position"] = (
                    road.get_lane_center(target_lane)
                )

                cut_out_done = True
                cut_out_count += 1

                print(
                    f"[{current_time:.2f}s] CUT-OUT: "
                    f"{cut_in_vehicle_id}"
                )

        # 5.7 Ego lane change controller

        lane_result = ego_lane_controller.update(
            ego_position=ego.position,
            ego_speed=ego.speed,
            vehicles=traffic,
            leader_gap=source_gap,
            dt=DT,
            anticipated_speed=source_speed,
            leader_is_braking=source_leader_braking
        )

        ego_lane = lane_result["lane"]
        ego_lateral = lane_result["lateral_position"]

        for event in lane_result["events"]:

            if event.get("event") == "EGO_LANE_CHANGE_COMPLETED":
                lane_change_count += 1

        control_lane = (
            lane_result["target_lane"]
            if lane_result["is_changing"]
            else lane_result["lane"]
        )

        # 5.8 Traffic lane changes and collision safety

        ego_view = {
            "position": ego.position,
            "speed": ego.speed,
            "lane": ego_lane,
            "lateral_position": ego_lateral
        }

        traffic_events = normalize_events(
            traffic_manager.update(
                traffic,
                DT,
                ego_vehicle=ego_view,
                ego_target_lane=(
                    lane_result["target_lane"]
                    if lane_result["is_changing"]
                    else None
                ),
                ego_lateral_position=ego_lateral
            )
        )

        # Collision-safety diagnostics

        ego_collision_braking = False

        ego_safety_event = {}

        ego_safety_trigger_vehicle = ""
        ego_safety_leader_vehicle = ""

        ego_safety_gap = ""
        ego_safety_center_distance = ""

        ego_safety_closing_speed = ""

        ego_safety_old_speed = ""
        ego_safety_new_speed = ""

        ego_safety_required_acceleration = ""

        ego_safety_rear_lane = ""
        ego_safety_leader_lane = ""

        ego_safety_rear_lateral = ""
        ego_safety_leader_lateral = ""

        ego_safety_lateral_distance = ""
        ego_safety_physical_overlap = ""

        ego_speed_before_safety = ego.speed

        for event in traffic_events:

            if event.get("vehicle_id") != "__EGO__":
                continue

            ego_safety_event = event

            ego_safety_trigger_vehicle = get_event_value(
                event,
                "vehicle_id"
            )

            ego_safety_leader_vehicle = get_event_value(
                event,
                "leader_id"
            )

            ego_safety_gap = get_event_value(
                event,
                "gap"
            )

            ego_safety_center_distance = get_event_value(
                event,
                "center_distance"
            )

            ego_safety_closing_speed = get_event_value(
                event,
                "closing_speed"
            )

            ego_safety_old_speed = get_event_value(
                event,
                "old_speed"
            )

            ego_safety_new_speed = get_event_value(
                event,
                "new_speed"
            )

            ego_safety_required_acceleration = get_event_value(
                event,
                "required_acceleration"
            )

            ego_safety_rear_lane = get_event_value(
                event,
                "rear_lane"
            )

            ego_safety_leader_lane = get_event_value(
                event,
                "leader_lane"
            )

            ego_safety_rear_lateral = get_event_value(
                event,
                "rear_lateral_position"
            )

            ego_safety_leader_lateral = get_event_value(
                event,
                "leader_lateral_position"
            )

            ego_safety_lateral_distance = get_event_value(
                event,
                "lateral_distance"
            )

            ego_safety_physical_overlap = get_event_value(
                event,
                "physical_lateral_overlap"
            )

            safe_speed = event.get("new_speed")

            if safe_speed is not None:

                ego.speed = min(
                    ego.speed,
                    max(0.0, safe_speed)
                )

                ego_collision_braking = True
                ego_collision_braking_count += 1

        # 5.9 Find leader in control lane

        leader_id, leader, true_gap = find_leader(
            ego.position,
            control_lane,
            traffic
        )

        if leader is None:

            true_gap = 200.0
            lead_speed = p.set_speed
            leader_braking = False
            lead_acceleration = 0.0

        else:

            lead_speed = leader["speed"]

            leader_braking = emergency_scenario.is_braking(
                leader_id
            )

            previous_speed = previous_traffic_speeds.get(
                leader_id,
                lead_speed
            )

            lead_acceleration = (
                lead_speed - previous_speed
            ) / DT

        minimum_gap = min(minimum_gap, true_gap)

        # 5.10 Radar measurement

        true_relative_speed = lead_speed - ego.speed

        radar_measurement = radar.measure(
            true_gap,
            true_relative_speed
        )

        forced_sensor_outage = (
            SENSOR_OUTAGE_START
            <= current_time
            < SENSOR_OUTAGE_END
        )

        if forced_sensor_outage:
            radar_measurement = None

        # 5.11 Sensor safety manager

        sensor_result = sensor_manager.update(
            radar_measurement,
            current_time
        )

        sensor_state = sensor_result["state"]
        sensor_state_counts[sensor_state] += 1

        # 5.12 Kalman filter

        if radar_measurement is not None:

            kalman_estimate = kalman_filter.update(
                radar_measurement[0],
                radar_measurement[1]
            )

        # 5.13 Sensor fusion

        relative_acceleration = (
            lead_acceleration - ego.acceleration
        )

        fusion_estimate = sensor_fusion.update(
            measurement=radar_measurement,
            relative_acceleration=relative_acceleration
        )

        # 5.14 Select estimated values for ACC

        if fusion_estimate is not None:

            estimated_gap = max(
                0.0,
                float(fusion_estimate[0])
            )

            estimated_relative_speed = float(
                fusion_estimate[1]
            )

            estimated_lead_speed = max(
                0.0,
                ego.speed + estimated_relative_speed
            )

        elif sensor_result["measurement"] is not None:

            estimated_gap = max(
                0.0,
                sensor_result["measurement"][0]
            )

            estimated_relative_speed = (
                sensor_result["measurement"][1]
            )

            estimated_lead_speed = max(
                0.0,
                ego.speed + estimated_relative_speed
            )

        else:

            estimated_gap = true_gap
            estimated_relative_speed = true_relative_speed
            estimated_lead_speed = lead_speed

        # 5.15 Adaptive following distance

        adaptive_time_gap = (
            adaptive_controller.calculate_time_gap(
                ego.speed,
                estimated_lead_speed
            )
        )

        target_gap = (
            p.standstill_gap
            + adaptive_time_gap * ego.speed
        )

        # 5.16 ACC control

        command = adaptive_controller.distance_control(
            ego.speed,
            estimated_gap,
            estimated_lead_speed
        )

        if sensor_result["acceleration_command"] is not None:

            command = min(
                command,
                sensor_result["acceleration_command"]
            )

        emergency, ttc, emergency_reason = determine_emergency(
            gap=true_gap,
            ego_speed=ego.speed,
            lead_speed=lead_speed,
            leader_braking=leader_braking
        )

        if leader_braking and not emergency:

            command = min(
                command,
                p.brake_comfort
            )

        if emergency:

            command = p.brake_emergency

        # 5.17 Update ego vehicle

        result = ego.update(
            command,
            emergency=emergency
        )

        # 5.18 Count emergency activations

        if emergency and not previous_emergency:
            ego_emergency_count += 1

        previous_emergency = emergency

        # 5.19 Count actual braking responses to leader braking

        ego_is_braking = result["acceleration"] < -0.1

        leader_braking_response = (
            leader_braking and ego_is_braking
        )

        if (
            leader_braking_response
            and not previous_leader_braking_response
        ):
            ego_braking_responses += 1

        previous_leader_braking_response = (
            leader_braking_response
        )

        # 5.20 Collision detection

        combined_vehicles = dict(traffic)

        combined_vehicles["__EGO__"] = {
            "position": ego.position,
            "speed": ego.speed,
            "lane": ego_lane,
            "lateral_position": ego_lateral
        }

        collisions = normalize_events(
            traffic_manager.collision_safety.check_collisions(
                combined_vehicles
            )
        )

        for collision in collisions:

            if not isinstance(collision, dict):
                continue

            first = collision.get(
                "rear_vehicle",
                collision.get("vehicle_1", "unknown")
            )

            second = collision.get(
                "front_vehicle",
                collision.get("vehicle_2", "unknown")
            )

            collision_pairs.add(
                tuple(
                    sorted(
                        (str(first), str(second))
                    )
                )
            )

        # 5.21 Save simulation data

        if kalman_estimate is not None:

            kalman_gap = float(kalman_estimate[0])
            kalman_relative_speed = float(kalman_estimate[1])

        else:

            kalman_gap = ""
            kalman_relative_speed = ""

        if fusion_estimate is not None:

            fusion_gap = float(fusion_estimate[0])
            fusion_relative_speed = float(fusion_estimate[1])

        else:

            fusion_gap = ""
            fusion_relative_speed = ""

        records.append({

            "time": current_time,

            "ego_position": ego.position,
            "ego_speed": ego.speed,
            "ego_acceleration": result["acceleration"],

            "ego_lane": ego_lane,
            "ego_lateral_position": ego_lateral,
            "control_lane": control_lane,

            "leader_id": leader_id or "",
            "true_leader_gap": true_gap,
            "estimated_leader_gap": estimated_gap,
            "leader_speed": lead_speed,
            "leader_braking": leader_braking,

            "ttc": ttc,
            "emergency_reason": emergency_reason,
            "leader_braking_response": leader_braking_response,

            "adaptive_time_gap": adaptive_time_gap,
            "target_gap": target_gap,

            "radar_measurement_valid": (
                radar_measurement is not None
            ),

            "sensor_state": sensor_state,

            "kalman_gap": kalman_gap,
            "kalman_relative_speed": kalman_relative_speed,

            "fusion_gap": fusion_gap,
            "fusion_relative_speed": fusion_relative_speed,

            "emergency": emergency,

            # Collision safety diagnostics
            "ego_collision_braking": ego_collision_braking,
            "ego_speed_before_safety": ego_speed_before_safety,

            "safety_trigger_vehicle": ego_safety_trigger_vehicle,
            "safety_leader_vehicle": ego_safety_leader_vehicle,

            "safety_gap": ego_safety_gap,
            "safety_center_distance": ego_safety_center_distance,
            "safety_closing_speed": ego_safety_closing_speed,

            "safety_old_speed": ego_safety_old_speed,
            "safety_new_speed": ego_safety_new_speed,
            "safety_required_acceleration": ego_safety_required_acceleration,

            "safety_rear_lane": ego_safety_rear_lane,
            "safety_leader_lane": ego_safety_leader_lane,

            "safety_rear_lateral": ego_safety_rear_lateral,
            "safety_leader_lateral": ego_safety_leader_lateral,

            "safety_lateral_distance": ego_safety_lateral_distance,
            "safety_physical_lateral_overlap": ego_safety_physical_overlap,

            "cut_in_vehicle": cut_in_vehicle_id or "",

            "traffic_vehicle_count": len(traffic)
        })

        # 5.22 Progress information

        if step % 400 == 0:

            print(
                f"Time: {current_time:6.1f}s | "
                f"Speed: {ego.speed:5.2f} m/s | "
                f"Lane: {ego_lane} | "
                f"Gap: {estimated_gap:6.2f} m | "
                f"Sensor: {sensor_state}"
            )

    # -----------------------------------------------------
    # 6. SAVE CSV
    # -----------------------------------------------------

    with open(
        CSV_PATH,
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=records[0].keys()
        )

        writer.writeheader()
        writer.writerows(records)

    # -----------------------------------------------------
    # 7. CREATE GRAPHS
    # -----------------------------------------------------

    times = [row["time"] for row in records]

    speeds = [
        row["ego_speed"]
        for row in records
    ]

    accelerations = [
        row["ego_acceleration"]
        for row in records
    ]

    gaps = [
        row["estimated_leader_gap"]
        for row in records
    ]

    true_gaps = [
        row["true_leader_gap"]
        for row in records
    ]

    lanes = [
        row["ego_lane"]
        for row in records
    ]

    sensor_states = [
        row["sensor_state"]
        for row in records
    ]

    fusion_gaps = [
        row["fusion_gap"]
        if row["fusion_gap"] != ""
        else float("nan")
        for row in records
    ]

    kalman_gaps = [
        row["kalman_gap"]
        if row["kalman_gap"] != ""
        else float("nan")
        for row in records
    ]

    state_mapping = {
        "STARTUP": 0,
        "NORMAL": 1,
        "DEGRADED": 2,
        "RECOVERING": 3,
        "FAILSAFE": 4
    }

    sensor_state_values = [
        state_mapping[state]
        for state in sensor_states
    ]

    fig, axes = plt.subplots(
        6,
        1,
        figsize=(13, 20),
        sharex=True
    )

    axes[0].plot(
        times,
        speeds,
        label="Ego Speed"
    )

    axes[0].axhline(
        p.set_speed,
        linestyle="--",
        label="Target Speed"
    )

    axes[0].set_ylabel("Speed (m/s)")
    axes[0].set_title("ACC Vehicle Speed")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(
        times,
        true_gaps,
        label="True Gap",
        alpha=0.6
    )

    axes[1].plot(
        times,
        gaps,
        label="Fused Estimated Gap"
    )

    axes[1].axhline(
        p.standstill_gap,
        linestyle="--",
        label="Standstill Gap"
    )

    axes[1].set_ylabel("Distance (m)")
    axes[1].set_title("Following Distance")
    axes[1].grid(True)
    axes[1].legend()

    axes[2].plot(
        times,
        accelerations,
        label="Ego Acceleration"
    )

    axes[2].axhline(
        p.brake_comfort,
        linestyle="--",
        label="Comfort Brake"
    )

    axes[2].axhline(
        p.brake_emergency,
        linestyle=":",
        label="Emergency Brake"
    )

    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].set_title("Acceleration and Braking")
    axes[2].grid(True)
    axes[2].legend()

    axes[3].step(
        times,
        lanes,
        where="post",
        label="Ego Lane"
    )

    axes[3].set_ylabel("Lane")
    axes[3].set_title("Ego Lane Changes")
    axes[3].set_yticks([0, 1, 2])
    axes[3].grid(True)
    axes[3].legend()

    axes[4].step(
        times,
        sensor_state_values,
        where="post",
        label="Sensor State"
    )

    axes[4].set_yticks(
        [0, 1, 2, 3, 4],
        ["STARTUP", "NORMAL", "DEGRADED", "RECOVERING", "FAILSAFE"]
    )

    axes[4].set_ylabel("Sensor State")
    axes[4].set_title("Radar and Sensor Safety Manager")
    axes[4].grid(True)

    axes[5].plot(
        times,
        true_gaps,
        label="True Gap",
        alpha=0.5
    )

    axes[5].plot(
        times,
        kalman_gaps,
        label="Kalman Estimate"
    )

    axes[5].plot(
        times,
        fusion_gaps,
        label="Sensor Fusion Estimate"
    )

    axes[5].set_ylabel("Distance (m)")
    axes[5].set_xlabel("Time (s)")
    axes[5].set_title("Kalman Filter and Sensor Fusion")
    axes[5].grid(True)
    axes[5].legend()

    for axis in axes:

        axis.axvspan(
            SENSOR_OUTAGE_START,
            SENSOR_OUTAGE_END,
            alpha=0.15
        )

    plt.tight_layout()
    plt.savefig(PLOT_PATH, dpi=150)
    plt.close(fig)

    # -----------------------------------------------------
    # 8. GENERATE SUMMARY REPORT
    # -----------------------------------------------------

    collision_detected = len(collision_pairs) > 0

    summary = [

        "FULL ACC SIMULATION SUMMARY",
        "=" * 50,

        f"Simulation duration: {SIMULATION_TIME:.1f} s",
        f"Time step: {DT:.3f} s",
        f"Recorded samples: {len(records)}",

        "",

        "VEHICLE RESULTS",
        "-" * 35,

        f"Traffic vehicles: {len(traffic)}",
        f"Final ego speed: {ego.speed:.2f} m/s",
        f"Final ego position: {ego.position:.2f} m",
        f"Final ego lane: {ego_lane}",
        f"Minimum leader gap: {minimum_gap:.2f} m",

        "",

        "ACC AND LANE CHANGE",
        "-" * 35,

        f"Ego lane changes completed: {lane_change_count}",
        f"Sudden braking events: {emergency_event_count}",
        f"Ego emergency activations: {ego_emergency_count}",
        f"Ego braking responses: {ego_braking_responses}",

        "",

        "COLLISION SAFETY DIAGNOSTICS",
        "-" * 35,

        f"Ego collision-safety braking events: {ego_collision_braking_count}",

        "",

        "CUT-IN / CUT-OUT",
        "-" * 35,

        f"Cut-in events: {cut_in_count}",
        f"Cut-out events: {cut_out_count}",

        "",

        "SENSOR SYSTEM",
        "-" * 35,

        f"Normal samples: {sensor_state_counts['NORMAL']}",
        f"Startup samples: {sensor_state_counts['STARTUP']}",
        f"Degraded samples: {sensor_state_counts['DEGRADED']}",
        f"Recovering samples: {sensor_state_counts['RECOVERING']}",
        f"Fail-safe samples: {sensor_state_counts['FAILSAFE']}",

        f"Forced outage: {SENSOR_OUTAGE_START:.1f}-{SENSOR_OUTAGE_END:.1f} s",

        "",

        "COLLISION SAFETY",
        "-" * 35,

        f"Collision pairs detected: {len(collision_pairs)}",
        f"Collision detected: {'YES' if collision_detected else 'NO'}",

        "",

        "COLLISION PAIRS",

        *(
            [
                f"{first} <-> {second}"
                for first, second in sorted(collision_pairs)
            ]
            if collision_pairs
            else ["None"]
        )
    ]

    summary_text = "\n".join(summary)

    with open(
        SUMMARY_PATH,
        "w",
        encoding="utf-8"
    ) as file:

        file.write(summary_text)

    # -----------------------------------------------------
    # 9. FINAL OUTPUT
    # -----------------------------------------------------

    print("\n" + "=" * 60)
    print(summary_text)
    print("=" * 60)

    print("\nRESULT FILES")
    print(CSV_PATH)
    print(SUMMARY_PATH)
    print(PLOT_PATH)

    print("\nFULL ACC SIMULATION COMPLETED")


if __name__ == "__main__":
    run_simulation()