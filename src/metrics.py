import numpy as np


def calculate_metrics(gaps, accelerations, target_gaps, dt):
    gaps = np.asarray(gaps)
    accelerations = np.asarray(accelerations)
    target_gaps = np.asarray(target_gaps)

    jerk = np.diff(accelerations) / dt

    return {
        "minimum_gap": float(np.min(gaps)),
        "collision": bool(np.any(gaps < 0)),
        "gap_rmse": float(np.sqrt(np.mean((gaps - target_gaps) ** 2))),
        "maximum_braking": float(np.min(accelerations)),
        "maximum_jerk": float(np.max(np.abs(jerk))) if len(jerk) else 0.0
    }
