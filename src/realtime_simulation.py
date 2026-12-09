import math
import pygame

from src.road_network import RoadNetwork
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.traffic_manager import TrafficManager
from src.traffic_lane_change import TrafficLaneChangeManager
from src.ego_lane_change import EgoLaneChangeController
from src.lane_keeping import LaneKeeping
from src.simulation_logger import SimulationLogger
from src.traffic_scenario import create_traffic_scenario
from src.emergency_scenario import EmergencyScenario
from src.traffic_collision_safety import TrafficCollisionSafety
from src.sensor import RadarSensor
from src.sensor_manager import SensorSafetyManager
from src.sensor_fusion import SensorFusion
from src import parameters as p


# --------------------------------------------------
# INITIALIZATION
# --------------------------------------------------

pygame.init()

WIDTH, HEIGHT = 1200, 750
SCREEN = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("ACC - Autonomous Driving Simulation")

CLOCK = pygame.time.Clock()
FPS = 60
SIM_DT = p.dt
SIMULATION_DURATION = p.simulation_time

ROAD = RoadNetwork(lane_count=3, lane_width=3.7)

ROAD_LEFT, ROAD_RIGHT = 250, 850
ROAD_WIDTH = ROAD_RIGHT - ROAD_LEFT

PANEL_LEFT = 880
PANEL_WIDTH = WIDTH - PANEL_LEFT

EGO_SCREEN_Y = 560
SCALE = 5.0

WHITE = (245, 245, 245)
BLACK = (20, 20, 20)
GRAY = (65, 65, 65)
DARK_GRAY = (35, 35, 35)
YELLOW = (245, 210, 50)
BLUE = (40, 130, 255)
RED = (230, 65, 65)
GREEN = (50, 200, 100)
ORANGE = (240, 150, 40)
LIGHT_GRAY = (175, 175, 175)
PANEL_LINE = (75, 75, 75)

FONT = pygame.font.SysFont("Arial", 20, bold=True)
SMALL_FONT = pygame.font.SysFont("Arial", 14)
TINY_FONT = pygame.font.SysFont("Arial", 12)


# --------------------------------------------------
# VEHICLE AND CONTROLLER SETUP
# --------------------------------------------------

ego = Vehicle(
    position=0.0,
    speed=20.0,
    road_condition="dry"
)

ego_lane = 1
ego_y = ROAD.get_lane_center(ego_lane)

acc = Controller()

radar_sensor = RadarSensor(
    delay_seconds=0.2,
    dropout_probability=0.05,
    seed=42
)

sensor_fusion = SensorFusion()

sensor_safety = SensorSafetyManager(
    hold_duration=0.5,
    fail_safe_acceleration=-2.0
)

sensor_state = "STARTUP"
sensor_outage = {"active": False}
estimated_gap = None
estimated_relative_speed = 0.0
sensor_leader_id = None

traffic_manager = TrafficManager(ego_lane=ego_lane)

ego_lane_controller = EgoLaneChangeController(
    road=ROAD,
    decision_gap=45.0,
    lane_change_duration=3.0,
    min_front_gap=15.0,
    min_rear_gap=10.0,
    safety_buffer=2.0,
    lane_change_cooldown=5.0
)

ego_lane_controller.initialize(ego_lane)

lane_keeping = LaneKeeping(road=ROAD)

traffic_lane_manager = TrafficLaneChangeManager(
    road=ROAD,
    decision_gap=25.0
)

emergency_scenario = EmergencyScenario(max_trigger_gap=70.0)
logger = SimulationLogger()

vehicles = create_traffic_scenario(ROAD)

global_collision_checker = TrafficCollisionSafety(
    min_gap=8.0,
    max_braking=8.0,
    vehicle_length=4.8,
    vehicle_width=1.9,
    lane_width=ROAD.lane_width
)

active_global_collision_pairs = set()
global_collision_count = 0


# --------------------------------------------------
# SIMULATION VARIABLES
# --------------------------------------------------

simulation_time = 0.0
accumulator = 0.0
road_offset = 0.0

paused = False
running = True
simulation_finished = False

simulation_speed = 3.0

leader_id = None
leader_gap = None
leader_speed = None

predicted_gap = None
relative_speed = 0.0
ttc = None

lane_evaluations = {}

event_log = []

minimum_gap = float("inf")
collision = False

emergency_count = 0
emergency_was_active = False

lane_change_count = 0
last_lane_event = "NONE"

active_braking_vehicles = set()
sudden_braking_count = 0

ego_response_count = 0
ego_was_responding = False


# --------------------------------------------------
# DISPLAY HELPERS
# --------------------------------------------------

def draw_text(text, x, y, color=WHITE, font=SMALL_FONT):
    rendered = font.render(str(text), True, color)
    SCREEN.blit(rendered, (x, y))


def draw_section(title, y):
    draw_text(title, PANEL_LEFT + 14, y, YELLOW, SMALL_FONT)

    pygame.draw.line(
        SCREEN,
        PANEL_LINE,
        (PANEL_LEFT + 14, y + 18),
        (WIDTH - 14, y + 18),
        1
    )


def format_distance(value):
    if value is None:
        return "N/A"

    if math.isinf(value):
        return "Clear"

    return f"{value:.1f} m"


def friendly_reason(reason):
    reasons = {
        "SAFE": "SAFE",
        "INSUFFICIENT_FRONT_GAP": "FRONT GAP TOO SMALL",
        "UNSAFE_REAR_APPROACH": "FAST REAR VEHICLE",
        "RELATIVE_SPEED_SAFETY_CHECK": "RELATIVE SPEED RISK"
    }

    return reasons.get(reason, reason)


def add_event(message):
    event_log.append(message)

    if len(event_log) > 8:
        event_log.pop(0)


# --------------------------------------------------
# ROAD AND VEHICLE DRAWING
# --------------------------------------------------

def get_screen_x(lateral_position):
    return ROAD_LEFT + (
        lateral_position / ROAD.road_width
    ) * ROAD_WIDTH


def get_screen_y(relative_position):
    return EGO_SCREEN_Y - relative_position * SCALE


def draw_road(offset):
    SCREEN.fill(DARK_GRAY)

    pygame.draw.rect(
        SCREEN,
        GRAY,
        (ROAD_LEFT, 0, ROAD_WIDTH, HEIGHT)
    )

    pygame.draw.line(
        SCREEN,
        WHITE,
        (ROAD_LEFT, 0),
        (ROAD_LEFT, HEIGHT),
        5
    )

    pygame.draw.line(
        SCREEN,
        WHITE,
        (ROAD_RIGHT, 0),
        (ROAD_RIGHT, HEIGHT),
        5
    )

    lane_width_pixels = ROAD_WIDTH / ROAD.lane_count

    for lane in range(1, ROAD.lane_count):
        x = ROAD_LEFT + lane * lane_width_pixels

        for y in range(-100, HEIGHT, 100):
            adjusted_y = (y + offset) % (HEIGHT + 100)

            pygame.draw.line(
                SCREEN,
                YELLOW,
                (int(x), adjusted_y),
                (int(x), adjusted_y + 50),
                3
            )


def draw_vehicle(x, y, color, label):
    rect = pygame.Rect(
        int(x - 19),
        int(y - 12),
        38,
        24
    )

    pygame.draw.rect(
        SCREEN,
        color,
        rect,
        border_radius=8
    )

    pygame.draw.rect(
        SCREEN,
        WHITE,
        rect,
        2,
        border_radius=8
    )

    windshield = pygame.Rect(
        rect.x + 6,
        rect.y + 4,
        rect.width - 12,
        7
    )

    pygame.draw.rect(
        SCREEN,
        (180, 220, 240),
        windshield,
        border_radius=4
    )

    label_text = TINY_FONT.render(
        label,
        True,
        WHITE
    )

    SCREEN.blit(
        label_text,
        (rect.x - 12, rect.y - 19)
    )


# --------------------------------------------------
# LANE EVALUATION
# --------------------------------------------------

def evaluate_lanes():
    evaluations = {}

    current_lane = ego_lane_controller.changer.current_lane

    for lane in ROAD.get_adjacent_lanes(current_lane):
        result = ego_lane_controller._evaluate_target_lane(
            target_lane=lane,
            ego_position=ego.position,
            ego_speed=ego.speed,
            vehicles=vehicles
        )

        evaluations[lane] = result

    return evaluations


# --------------------------------------------------
# ADVANCED DASHBOARD
# --------------------------------------------------

def draw_dashboard():
    pygame.draw.rect(
        SCREEN,
        BLACK,
        (PANEL_LEFT, 0, PANEL_WIDTH, HEIGHT)
    )

    y = 10

    draw_text(
        "ACC CONTROL CENTER",
        PANEL_LEFT + 14,
        y,
        WHITE,
        FONT
    )

    y += 26

    draw_text(
        f"SIM TIME: {simulation_time:.1f} s",
        PANEL_LEFT + 14,
        y,
        LIGHT_GRAY,
        TINY_FONT
    )

    draw_text(
        f"SPEED: {simulation_speed:.0f}x (1/2/3)",
        PANEL_LEFT + 145,
        y,
        GREEN,
        TINY_FONT
    )

    y += 20

    draw_section("EGO VEHICLE", y)
    y += 22

    lane_status = (
        "CHANGING"
        if ego_lane_controller.changer.is_changing
        else "LANE KEEPING"
    )

    draw_text(
        f"Speed: {ego.speed * 3.6:.1f} km/h",
        PANEL_LEFT + 14,
        y,
        GREEN
    )
    y += 17

    draw_text(
        f"Acceleration: {ego.acceleration:.2f} m/s2",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Current lane: {ego_lane + 1}",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Driving mode: {lane_status}",
        PANEL_LEFT + 14,
        y,
        ORANGE if lane_status == "CHANGING" else GREEN
    )
    y += 17

    draw_text(
        "Road: Dry Asphalt (Fixed)",
        PANEL_LEFT + 14,
        y,
        YELLOW
    )
    y += 17

    brake_text = (
        f"ACC: {'ACTIVE' if leader_id else 'SPEED CONTROL'}"
        f" | Brake: {p.brake_comfort:.1f}"
        f" / {p.brake_emergency:.1f}"
    )

    draw_text(
        brake_text,
        PANEL_LEFT + 14,
        y,
        LIGHT_GRAY,
        TINY_FONT
    )
    y += 20

    draw_section("FRONT VEHICLE PERCEPTION", y)
    y += 22

    draw_text(
        f"Detected: {leader_id or 'No vehicle'}",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Distance: {format_distance(leader_gap)}",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    speed_text = (
        f"Leader speed: {leader_speed * 3.6:.1f} km/h"
        if leader_speed is not None
        else "Leader speed: N/A"
    )

    draw_text(
        speed_text,
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Closing speed: {relative_speed:.2f} m/s",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Predicted gap (2s): {format_distance(predicted_gap)}",
        PANEL_LEFT + 14,
        y,
        YELLOW
    )
    y += 17

    ttc_text = (
        f"TTC: {ttc:.2f} s"
        if ttc is not None
        else "TTC: N/A"
    )

    ttc_color = (
        RED if ttc is not None and ttc < 3.0
        else GREEN
    )

    draw_text(
        ttc_text,
        PANEL_LEFT + 14,
        y,
        ttc_color
    )
    y += 17

    leader_braking = (
        leader_id is not None
        and emergency_scenario.is_braking(leader_id)
    )

    draw_text(
        f"Leader sudden braking: {'YES' if leader_braking else 'NO'}",
        PANEL_LEFT + 14,
        y,
        RED if leader_braking else LIGHT_GRAY
    )
    y += 17

    draw_text(
        f"Radar / Fusion: {sensor_state} | Outage: {'ON' if sensor_outage['active'] else 'OFF'}",
        PANEL_LEFT + 14,
        y,
        GREEN if sensor_state == "NORMAL" else ORANGE
    )
    y += 17

    draw_text(
        f"Estimated distance: {format_distance(estimated_gap)}",
        PANEL_LEFT + 14,
        y,
        YELLOW
    )
    y += 21

    draw_section("LANE CHANGE EVALUATION", y)
    y += 22

    current_lane = ego_lane_controller.changer.current_lane
    adjacent_lanes = ROAD.get_adjacent_lanes(current_lane)

    for lane in adjacent_lanes:
        result = lane_evaluations.get(lane)

        if result is None:
            continue

        safe = result["safe"]
        color = GREEN if safe else RED

        draw_text(
            f"Lane {lane + 1}: {'SAFE' if safe else 'UNSAFE'}",
            PANEL_LEFT + 14,
            y,
            color
        )
        y += 16

        reason = friendly_reason(result["reason"])

        draw_text(
            reason[:38],
            PANEL_LEFT + 14,
            y,
            LIGHT_GRAY,
            TINY_FONT
        )
        y += 18

    y += 4
    draw_section("SYSTEM STATUS", y)
    y += 22

    draw_text(
        f"Lane changes: {lane_change_count}",
        PANEL_LEFT + 14,
        y
    )
    y += 17

    draw_text(
        f"Sudden braking events: {sudden_braking_count}",
        PANEL_LEFT + 14,
        y,
        RED if active_braking_vehicles else LIGHT_GRAY
    )
    y += 17

    draw_text(
        f"Ego braking responses: {ego_response_count}",
        PANEL_LEFT + 14,
        y,
        ORANGE
    )
    y += 17

    draw_text(
        f"Emergency braking events: {emergency_count}",
        PANEL_LEFT + 14,
        y,
        ORANGE
    )
    y += 17

    draw_text(
        f"Collision: {'YES' if collision else 'NO'}",
        PANEL_LEFT + 14,
        y,
        RED if collision else GREEN
    )
    y += 21

    draw_section("LIVE SYSTEM EVENTS", y)
    y += 22

    visible_events = event_log[-4:]

    for index, message in enumerate(visible_events):
        if y + 14 > HEIGHT - 6:
            break

        draw_text(
            message[:42],
            PANEL_LEFT + 14,
            y,
            YELLOW if index == len(visible_events) - 1 else LIGHT_GRAY,
            TINY_FONT
        )
        y += 15


# --------------------------------------------------
# SIMULATION UPDATE
# --------------------------------------------------

def update_simulation():
    global simulation_time
    global ego_lane
    global ego_y
    global leader_id
    global leader_gap
    global leader_speed
    global predicted_gap
    global relative_speed
    global ttc
    global lane_evaluations
    global minimum_gap
    global collision
    global emergency_count
    global emergency_was_active
    global lane_change_count
    global last_lane_event
    global sudden_braking_count
    global active_braking_vehicles
    global ego_response_count
    global ego_was_responding
    global global_collision_count
    global active_global_collision_pairs
    global radar_sensor, sensor_fusion, sensor_safety
    global sensor_state, estimated_gap, estimated_relative_speed
    global sensor_leader_id

    simulation_time += SIM_DT

    step_events = []

    # 1. Move traffic vehicles.
    for vehicle in vehicles.values():
        vehicle["position"] += vehicle["speed"] * SIM_DT

    # 2. Detect the leader in the ego vehicle's current lane.
    traffic_manager.ego_lane = ego_lane

    traffic_manager.update(
        ego.position,
        vehicles
    )

    # 3. Trigger sudden braking on a nearby actual ego-lane leader.
    braking_events = emergency_scenario.update(
        simulation_time,
        vehicles,
        SIM_DT,
        ego_position=ego.position,
        ego_lane=ego_lane
    )

    active_braking_vehicles = set(
        emergency_scenario.active_events.keys()
    )

    for event in braking_events:
        step_events.append(event)

        if event["event"] == "SUDDEN_BRAKING_STARTED":
            sudden_braking_count += 1

            add_event(
                f"{event['vehicle_id']} SUDDEN BRAKING"
            )

            print(
                f"Time {simulation_time:.2f} s | "
                f"Traffic emergency: {event}"
            )

        elif event["event"] == "SUDDEN_BRAKING_COMPLETED":
            add_event(
                f"{event['vehicle_id']} braking completed"
            )

            print(
                f"Time {simulation_time:.2f} s | "
                f"Traffic event: {event}"
            )

    # 4. Refresh leader information.
    traffic_manager.ego_lane = ego_lane

    traffic = traffic_manager.update(
        ego.position,
        vehicles
    )

    source_leader_gap = traffic["gap"]
    source_leader_id = traffic["leader_id"]

    anticipated_speed = (
        traffic["speed"]
        if source_leader_id is not None
        else ego.speed
    )

    source_leader_is_braking = (
        source_leader_id is not None
        and emergency_scenario.is_braking(source_leader_id)
    )

    # 5. Ego autonomous lane-change decision.
    lane_result = ego_lane_controller.update(
        ego_position=ego.position,
        ego_speed=ego.speed,
        vehicles=vehicles,
        leader_gap=source_leader_gap,
        dt=SIM_DT,
        anticipated_speed=anticipated_speed,
        leader_is_braking=source_leader_is_braking
    )

    ego_y = lane_result["lateral_position"]

    for event in lane_result["events"]:
        step_events.append(event)

        last_lane_event = event["event"]

        add_event(event["event"].replace("_", " "))

        print(
            f"Time {simulation_time:.2f} s | "
            f"Ego event: {event}"
        )

        if event["event"] == "EGO_LANE_CHANGE_COMPLETED":
            lane_change_count += 1

    # 6. Determine lane used for ACC leader detection.
    if lane_result["is_changing"]:
        control_lane = lane_result["target_lane"]
    else:
        control_lane = lane_result["lane"]

    ego_lane = lane_result["lane"]

    # 7. Protect ego current and target lanes.
    ego_safety_data = {
        "position": ego.position,
        "speed": ego.speed,
        "lane": ego_lane,
        "lateral_position": ego_y
    }

    protected_target_lane = (
        lane_result["target_lane"]
        if lane_result["is_changing"]
        else None
    )

    traffic_lane_manager.collision_safety.max_braking = (
        abs(p.brake_emergency)
    )

    traffic_events = traffic_lane_manager.update(
        vehicles,
        SIM_DT,
        ego_vehicle=ego_safety_data,
        ego_target_lane=protected_target_lane,
        ego_lateral_position=ego_y
    )

    ego_safety_speed_limit = None

    for event in traffic_events:

        if event.get("vehicle_id") == "__EGO__":
            new_speed = event.get("new_speed")

            print(
                f"\n[EGO SAFETY BRAKE] "
                f"Time: {simulation_time:.2f}s | "
                f"Leader: {event.get('leader_id')} | "
                f"Gap: {event.get('gap', 0):.2f}m | "
                f"Closing speed: {event.get('closing_speed', 0):.2f}m/s | "
                f"Ego lateral position: {ego_y:.2f}m | "
                f"Current lane: {ego_lane} | "
                f"Target lane: {protected_target_lane} | "
                f"Speed: {event.get('old_speed', 0):.2f} -> "
                f"{event.get('new_speed', 0):.2f}m/s"
            )

            if new_speed is not None:
                if ego_safety_speed_limit is None:
                    ego_safety_speed_limit = new_speed
                else:
                    ego_safety_speed_limit = min(
                        ego_safety_speed_limit,
                        new_speed
                    )

        step_events.append(event)

        add_event(
            f"{event['vehicle_id']}: {event['event']}"
        )

        print(
            f"Time {simulation_time:.2f} s | "
            f"Traffic event: {event}"
        )

    # 8. Refresh leader after lane changes.
    traffic_manager.ego_lane = control_lane

    traffic = traffic_manager.update(
        ego.position,
        vehicles
    )

    leader_id = traffic["leader_id"]
    leader_gap = traffic["gap"]
    leader_speed = traffic["speed"]

    # 8.5. Radar, sensor fusion and sensor safety.
    if leader_id is not None:

        if sensor_leader_id != leader_id:
            radar_sensor = RadarSensor(
                delay_seconds=0.2,
                dropout_probability=0.05,
                seed=42
            )
            sensor_fusion = SensorFusion()
            sensor_safety = SensorSafetyManager(
                hold_duration=0.5,
                fail_safe_acceleration=-2.0
            )
            sensor_leader_id = leader_id

        raw_relative_speed = leader_speed - ego.speed

        radar_measurement = (
            None
            if sensor_outage["active"]
            else radar_sensor.measure(
                leader_gap,
                raw_relative_speed
            )
        )

        safety_result = sensor_safety.update(
            radar_measurement,
            simulation_time
        )

        sensor_state = safety_result["state"]

        estimate = sensor_fusion.update(
            measurement=radar_measurement,
            relative_acceleration=0.0
        )

        if estimate is not None:
            estimated_gap = max(0.0, float(estimate[0]))
            estimated_relative_speed = -float(estimate[1])
        else:
            estimated_gap = None
            estimated_relative_speed = 0.0

    else:
        sensor_leader_id = None
        sensor_state = "NO_LEADER"
        estimated_gap = None
        estimated_relative_speed = 0.0

    # 9. Lane keeping.
    if not lane_result["is_changing"]:
        keeping = lane_keeping.update(
            ego_y,
            ego_lane,
            SIM_DT
        )

        ego_y = keeping["lateral_position"]

    # 10. Sensor-based ACC control and prediction.
    relative_speed = 0.0
    predicted_gap = None
    ttc = None
    emergency = False

    # Ani fren kontrolü radar ölçümünden bağımsız yapılır.
    # Böylece radar gecikmesi veya ölçüm kaybı frenlemeyi geciktirmez.
    leader_is_braking = (
        leader_id is not None
        and emergency_scenario.is_braking(leader_id)
    )

    if leader_id is None:
        command = acc.speed_control(ego.speed)

    elif estimated_gap is not None:

        relative_speed = estimated_relative_speed

        estimated_leader_speed = max(
            0.0,
            ego.speed - estimated_relative_speed
        )

        predicted_gap = (
            estimated_gap - relative_speed * 2.0
        )

        if relative_speed > 0:
            ttc = estimated_gap / relative_speed

        emergency = acc.safety_control(
            estimated_gap,
            ego.speed,
            estimated_leader_speed
        )

        command = acc.distance_control(
            ego.speed,
            estimated_gap,
            estimated_leader_speed
        )

        # Ani fren algılanır algılanmaz acil fren uygula.
        if leader_is_braking:
            emergency = True
            command = p.brake_emergency

        elif emergency:
            command = p.brake_emergency

    else:
        # Radar ölçümü yoksa bile gerçek ani fren bilgisini kullan.
        if leader_is_braking:
            emergency = True
            command = p.brake_emergency
        else:
            command = acc.speed_control(ego.speed)

    # Sensor fail-safe braking.
    if sensor_state == "FAILSAFE":
        command = min(
            command,
            sensor_safety.fail_safe_acceleration
        )

    if leader_gap is not None and leader_gap > 0:
        minimum_gap = min(minimum_gap, leader_gap)

    # Apply collision-safety braking to ego.
    if ego_safety_speed_limit is not None:
        safety_acceleration = (
            ego_safety_speed_limit - ego.speed
        ) / SIM_DT

        command = min(command, safety_acceleration)
        emergency = True

    # 11. Update ego vehicle.
    ego.update(
        command,
        emergency=emergency
    )

    # 12. Detect physical collisions among ego and all traffic vehicles.
    collision_snapshot = dict(vehicles)

    collision_snapshot["EGO"] = {
        "position": ego.position,
        "speed": ego.speed,
        "lane": ego_lane,
        "lateral_position": ego_y
    }

    detected_collisions = global_collision_checker.check_collisions(
        collision_snapshot
    )

    current_collision_pairs = set()

    for detected in detected_collisions:
        pair = (
            detected["rear_vehicle"],
            detected["front_vehicle"]
        )

        current_collision_pairs.add(pair)
        collision = True

        if pair not in active_global_collision_pairs:
            global_collision_count += 1

            collision_event = {
                "event": "VEHICLE_COLLISION_DETECTED",
                "rear_vehicle": detected["rear_vehicle"],
                "front_vehicle": detected["front_vehicle"],
                "center_distance": detected["center_distance"],
                "lateral_distance": detected["lateral_distance"]
            }

            step_events.append(collision_event)

            add_event(
                f"COLLISION: {detected['rear_vehicle']} / "
                f"{detected['front_vehicle']}"
            )

            print(
                f"Time {simulation_time:.2f} s | "
                f"Collision detected: {collision_event}"
            )

    active_global_collision_pairs = current_collision_pairs

    # 13. Count emergency braking episodes.
    if emergency and not emergency_was_active:
        emergency_count += 1

        step_events.append({
            "event": "EGO_EMERGENCY_BRAKING",
            "leader_id": leader_id,
            "gap": leader_gap,
            "ttc": ttc
        })

        add_event("EGO EMERGENCY BRAKING")

    emergency_was_active = emergency

    # 14. Count response to sudden braking.
    leader_is_braking = (
        leader_id is not None
        and emergency_scenario.is_braking(leader_id)
    )

    ego_responding = (
        leader_is_braking
        and command < -0.5
        and ego.acceleration < -0.2
    )

    if ego_responding and not ego_was_responding:
        ego_response_count += 1

        response_event = {
            "event": "EGO_RESPONSE_TO_SUDDEN_BRAKING",
            "leader_id": leader_id,
            "commanded_acceleration": command,
            "actual_acceleration": ego.acceleration,
            "gap": leader_gap
        }

        step_events.append(response_event)

        add_event("EGO RESPONDING TO BRAKING")

        print(
            f"Time {simulation_time:.2f} s | "
            f"Ego braking response: {response_event}"
        )

    ego_was_responding = ego_responding

    # 15. Update lane evaluations.
    lane_evaluations = evaluate_lanes()

    # 16. Determine current decision.
    if emergency:
        decision = "EMERGENCY BRAKING"

    elif ego_responding:
        decision = "RESPONDING TO SUDDEN BRAKING"

    elif any(
        item.get("event") == "EGO_LANE_CHANGE_STARTED"
        for item in step_events
    ):
        decision = "LANE CHANGE STARTED"

    elif leader_id is None:
        decision = "FREE SPEED CONTROL"

    else:
        decision = "ACC FOLLOWING"

    # 17. Record simulation data.
    logger.record({
        "simulation_time": simulation_time,
        "ego_position": ego.position,
        "ego_speed": ego.speed,
        "ego_acceleration": ego.acceleration,
        "ego_lane": ego_lane,
        "lane_count": ROAD.lane_count,
        "lane_change_active": lane_result["is_changing"],
        "leader_id": leader_id,
        "leader_gap": leader_gap,
        "leader_speed": leader_speed,
        "sensor_state": sensor_state,
        "sensor_outage": sensor_outage["active"],
        "estimated_gap": estimated_gap,
        "estimated_relative_speed": estimated_relative_speed,
        "relative_speed": relative_speed,
        "predicted_gap": predicted_gap,
        "ttc": ttc,
        "lane_evaluations": lane_evaluations,
        "emergency": emergency,
        "collision": collision,
        "decision": decision,
        "events": step_events
    })


# --------------------------------------------------
# FINAL RESULT SCREEN
# --------------------------------------------------

def draw_final_results():
    overlay = pygame.Surface(
        (ROAD_WIDTH, HEIGHT),
        pygame.SRCALPHA
    )

    overlay.fill((0, 0, 0, 205))
    SCREEN.blit(overlay, (ROAD_LEFT, 0))

    title_font = pygame.font.SysFont(
        "Arial",
        36,
        bold=True
    )

    title = title_font.render(
        "SIMULATION COMPLETED",
        True,
        GREEN
    )

    SCREEN.blit(
        title,
        (ROAD_LEFT + 75, 135)
    )

    if math.isinf(minimum_gap):
        minimum_gap_text = "N/A"
    else:
        minimum_gap_text = f"{minimum_gap:.2f} m"

    results = [
        f"Simulation duration: {simulation_time:.1f} s",
        f"Traffic vehicles: {len(vehicles)}",
        f"Final speed: {ego.speed * 3.6:.1f} km/h",
        f"Final position: {ego.position:.2f} m",
        f"Final lane: {ego_lane + 1}",
        f"Lane changes: {lane_change_count}",
        f"Sudden braking events: {sudden_braking_count}",
        f"Ego braking responses: {ego_response_count}",
        f"Emergency braking events: {emergency_count}",
        f"Minimum leader gap: {minimum_gap_text}",
        f"Collision episodes: {global_collision_count}",
        f"Collision detected: {'YES' if collision else 'NO'}"
    ]

    for index, result in enumerate(results):
        result_text = SMALL_FONT.render(
            result,
            True,
            WHITE
        )

        SCREEN.blit(
            result_text,
            (
                ROAD_LEFT + 165,
                205 + index * 29
            )
        )

    instruction = FONT.render(
        "Press ESC to exit",
        True,
        YELLOW
    )

    SCREEN.blit(
        instruction,
        (ROAD_LEFT + 195, 585)
    )


# --------------------------------------------------
# MAIN LOOP
# --------------------------------------------------

def main():
    global running
    global paused
    global accumulator
    global road_offset
    global simulation_speed
    global simulation_finished
    global simulation_time

    try:
        while running:

            frame_time = min(
                CLOCK.tick(FPS) / 1000.0,
                0.1
            )

            for event in pygame.event.get():

                if event.type == pygame.QUIT:
                    running = False

                elif event.type == pygame.KEYDOWN:

                    if event.key == pygame.K_ESCAPE:
                        running = False

                    elif event.key == pygame.K_SPACE:
                        if not simulation_finished:
                            paused = not paused

                    elif event.key == pygame.K_f:
                        if not simulation_finished:
                            sensor_outage["active"] = not sensor_outage["active"]

                            add_event(
                                "RADAR OUTAGE: "
                                + (
                                    "ACTIVE"
                                    if sensor_outage["active"]
                                    else "RESTORED"
                                )
                            )

                    elif event.key == pygame.K_1:
                        simulation_speed = 1.0
                        add_event("Simulation speed: 1x")

                    elif event.key == pygame.K_2:
                        simulation_speed = 2.0
                        add_event("Simulation speed: 2x")

                    elif event.key == pygame.K_3:
                        simulation_speed = 3.0
                        add_event("Simulation speed: 3x")

            # FINITE SIMULATION UPDATE
            if not paused and not simulation_finished:

                accumulator += frame_time * simulation_speed

                while (
                    accumulator >= SIM_DT
                    and simulation_time < SIMULATION_DURATION
                ):
                    update_simulation()
                    accumulator -= SIM_DT

                if simulation_time >= SIMULATION_DURATION - 1e-9:
                    simulation_time = SIMULATION_DURATION
                    simulation_finished = True
                    accumulator = 0.0

                    add_event("SIMULATION COMPLETED")

                    print("\nSIMULATION COMPLETED")
                    print("----------------------------")
                    print(f"Duration: {simulation_time:.2f} s")
                    print(f"Final speed: {ego.speed:.2f} m/s")
                    print(f"Final position: {ego.position:.2f} m")
                    print(f"Final lane: {ego_lane + 1}")
                    print(f"Lane changes: {lane_change_count}")
                    print(f"Sudden braking: {sudden_braking_count}")
                    print(f"Ego braking responses: {ego_response_count}")
                    print(f"Emergency braking events: {emergency_count}")
                    print(f"Collision: {'YES' if collision else 'NO'}")

            if not paused and not simulation_finished:
                road_offset = (
                    road_offset
                    + ego.speed * 5.0 * frame_time * simulation_speed
                ) % 100

            # DRAW ROAD
            draw_road(road_offset)

            # DRAW TRAFFIC VEHICLES
            for vehicle_id, vehicle in vehicles.items():

                relative_position = (
                    vehicle["position"] - ego.position
                )

                screen_y = get_screen_y(relative_position)

                if -100 <= screen_y <= HEIGHT + 100:

                    screen_x = get_screen_x(
                        vehicle["lateral_position"]
                    )

                    vehicle_color = (
                        RED
                        if emergency_scenario.is_braking(vehicle_id)
                        else vehicle["color"]
                    )

                    draw_vehicle(
                        screen_x,
                        screen_y,
                        vehicle_color,
                        vehicle_id
                    )

            # DRAW EGO VEHICLE
            ego_screen_x = get_screen_x(ego_y)

            draw_vehicle(
                ego_screen_x,
                EGO_SCREEN_Y,
                BLUE,
                "EGO"
            )

            # DRAW DASHBOARD
            draw_dashboard()

            if paused and not simulation_finished:
                pause_text = FONT.render(
                    "PAUSED",
                    True,
                    WHITE
                )

                SCREEN.blit(
                    pause_text,
                    (ROAD_LEFT + 230, 40)
                )

            # DRAW FINAL RESULTS
            if simulation_finished:
                draw_final_results()

            pygame.display.flip()

    finally:
        logger.close(
            simulation_time,
            ego,
            ego_lane,
            collision
        )

        print("\nREAL-TIME ACC SIMULATION SUMMARY")
        print("----------------------------")
        print(f"Simulation time: {simulation_time:.2f} s")
        print(f"Vehicle count: {len(vehicles)}")
        print(f"Sudden braking events: {sudden_braking_count}")
        print(f"Ego braking responses: {ego_response_count}")
        print(f"Final speed: {ego.speed:.2f} m/s")
        print(f"Final position: {ego.position:.2f} m")
        print(f"Final lane: {ego_lane + 1}")

        if math.isinf(minimum_gap):
            print("Minimum gap: N/A")
        else:
            print(f"Minimum gap: {minimum_gap:.2f} m")

        print(f"Lane changes: {lane_change_count}")
        print(f"Emergency braking events: {emergency_count}")
        print(f"Detected collision episodes: {global_collision_count}")
        print(f"Collision: {collision}")

        pygame.quit()


if __name__ == "__main__":
    main()