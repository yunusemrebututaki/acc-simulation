from pathlib import Path

results_dir = Path("results")

files = sorted(results_dir.iterdir())

print("\nPROJECT RESULTS INVENTORY")
print("-------------------------")

total_files = 0

for file in files:
    if file.is_file():
        size_kb = file.stat().st_size / 1024
        print(f"{file.name:<45} {size_kb:>8.2f} KB")
        total_files += 1

print("\n-------------------------")
print(f"Total result files: {total_files}")

plots = [f for f in files if f.suffix.lower() == ".png"]
reports = [
    f for f in files
    if f.suffix.lower() in [".txt", ".csv"]
]

print(f"PNG graphics: {len(plots)}")
print(f"Reports: {len(reports)}")
