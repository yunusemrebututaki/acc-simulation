"""
Create a README-ready GIF from the actual integrated Pygame ACC simulation.

Run from the repository root:
    python -m src.generate_integrated_animation
"""
import os

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

from contextlib import redirect_stdout, redirect_stderr
import io
from pathlib import Path

import pygame
from PIL import Image

from src import realtime_simulation as sim


def render_frame():
    """Render one frame using the same drawing functions as the live simulation."""
    sim.draw_road(sim.road_offset)

    for vehicle_id, vehicle in sim.vehicles.items():
        relative_position = vehicle["position"] - sim.ego.position
        screen_y = sim.get_screen_y(relative_position)

        if -100 <= screen_y <= sim.HEIGHT + 100:
            screen_x = sim.get_screen_x(vehicle["lateral_position"])
            color = (
                sim.RED
                if sim.emergency_scenario.is_braking(vehicle_id)
                else vehicle["color"]
            )
            sim.draw_vehicle(screen_x, screen_y, color, vehicle_id)

    ego_x = sim.get_screen_x(sim.ego_y)
    sim.draw_vehicle(ego_x, sim.EGO_SCREEN_Y, sim.BLUE, "EGO")
    sim.draw_dashboard()

    if sim.simulation_finished:
        sim.draw_final_results()

    pygame.display.flip()
    raw = pygame.image.tostring(sim.SCREEN, "RGB")
    return Image.frombytes("RGB", sim.SCREEN.get_size(), raw)


def main():
    output = Path("results/acc_animation.gif")
    output.parent.mkdir(parents=True, exist_ok=True)

    frames = []
    capture_interval = 0.5  # simulation seconds
    next_capture = 0.0
    steps_per_frame = max(1, round(capture_interval / sim.SIM_DT))

    # Run the actual integrated 100-second simulation without real-time waiting.
    sink = io.StringIO()
    try:
        with redirect_stdout(sink), redirect_stderr(sink):
            while sim.simulation_time < sim.SIMULATION_DURATION - 1e-9:
                for _ in range(steps_per_frame):
                    if sim.simulation_time >= sim.SIMULATION_DURATION - 1e-9:
                        break
                    sim.update_simulation()
                    sim.road_offset = (
                        sim.road_offset + sim.ego.speed * 5.0 * sim.SIM_DT
                    ) % 100

                if sim.simulation_time + 1e-9 >= next_capture:
                    frames.append(render_frame())
                    next_capture += capture_interval

            sim.simulation_finished = True
            frames.append(render_frame())
    finally:
        sim.logger.close(
            sim.simulation_time, sim.ego, sim.ego_lane, sim.collision
        )
        pygame.quit()

    # Scale the actual Pygame dashboard to a compact README-friendly width.
    target_width = 960
    converted = []
    for frame in frames:
        height = round(frame.height * target_width / frame.width)
        frame = frame.resize((target_width, height), Image.Resampling.LANCZOS)
        converted.append(frame.quantize(colors=128, method=Image.Quantize.MEDIANCUT))

    converted[0].save(
        output,
        save_all=True,
        append_images=converted[1:],
        duration=100,
        loop=0,
        optimize=True,
        disposal=2,
    )

    print(f"GIF created: {output}")
    print(f"Frames: {len(converted)}")
    print(f"Duration: {sim.SIMULATION_DURATION:.1f} s simulated")
    print(f"Lane changes: {sim.lane_change_count}")
    print(f"Sudden braking events: {sim.sudden_braking_count}")
    print(f"Ego braking responses: {sim.ego_response_count}")
    print(f"Collisions: {sim.global_collision_count}")
    print(f"File size: {output.stat().st_size / (1024 * 1024):.2f} MB")


if __name__ == "__main__":
    main()
