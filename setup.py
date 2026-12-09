from pathlib import Path

folders = ["src", "results", "docs"]

for folder in folders:
    Path(folder).mkdir(parents=True, exist_ok=True)

files = {
    "requirements.txt": "numpy\nmatplotlib\npillow\n",
    ".gitignore": "__pycache__/\n.venv/\n*.pyc\n",
    "src/__init__.py": "",
    "src/parameters.py": """# Simülasyon ayarları

dt = 0.05
simulation_time = 100.0

ego_initial_position = 0.0
ego_initial_speed = 20.0
set_speed = 30.0
engine_lag = 0.4

lead_initial_gap = 60.0
lead_initial_speed = 25.0

accel_max = 2.0
brake_comfort = -3.5
brake_emergency = -8.0
jerk_limit = 2.5

time_gap = 1.5
standstill_gap = 5.0
radar_range = 100.0

kp_speed = 0.4
k_gap = 0.25
k_speed_diff = 0.8

cut_in_time = 30.0
cut_in_gap = 15.0
cut_in_speed = 20.0

stop_duration = 10.0

radar_distance_noise = 0.5
radar_speed_noise = 0.3

monte_carlo_runs = 50
random_seed = 42
"""
}

for filename, content in files.items():
    Path(filename).write_text(content, encoding="utf-8")

print("Kurulum tamamlandi!")
