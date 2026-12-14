# Experiment experiment_ekf

10 runs of the full mission (waypoints → search → approach → 5 s hold at 1 m → land), each in a fresh headless sim. Wind 0.5–2.5 m/s random direction plus the world's gusts; GPS/baro noise on. Hold statistics are over each successful run's completed 5 s hold. Errors are measured against Gazebo ground truth.

**Success: 9/10**

| Run | OK | Wind | Duration (s) | Search (°) | Settle (s) | True range (m) | True lateral (m) | Note |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | ✗ | 2.4 m/s @ 161° | None | 50.2 |  |  |  | approach timed out |
| 2 | ✓ | 0.6 m/s @ -149° | 94.4 | 54.4 | 13.6 | 0.986 | +0.008 |  |
| 3 | ✓ | 2.2 m/s @ 85° | 90.1 | 53.7 | 13.7 | 0.944 | -0.028 |  |
| 4 | ✓ | 1.8 m/s @ -69° | 94.4 | 53.5 | 13.4 | 0.984 | +0.019 |  |
| 5 | ✓ | 1.7 m/s @ 38° | 90.0 | 54.7 | 13.6 | 0.947 | -0.000 |  |
| 6 | ✓ | 1.7 m/s @ -123° | 105.8 | 52.5 | 20.3 | 1.042 | +0.036 |  |
| 7 | ✓ | 1.4 m/s @ -38° | 95.3 | 52.4 | 13.1 | 0.962 | -0.006 |  |
| 8 | ✓ | 1.9 m/s @ 178° | 104.6 | 50.3 | 19.3 | 1.021 | -0.027 |  |
| 9 | ✓ | 2.4 m/s @ 16° | 94.4 | 54.9 | 12.7 | 0.950 | -0.008 |  |
| 10 | ✓ | 1.4 m/s @ -83° | 95.6 | 53.8 | 13.8 | 0.994 | +0.008 |  |

## Waypoints (true position error)

| Waypoint | Target (m) | When the hold starts (settled) | Mean over the 2 s hold | End of hold | Drone's own estimate (mean over hold) |
| --- | --- | --- | --- | --- | --- |
| WP1 | (0, -3, 2) | 0.089 ± 0.024 m (max 0.147) | 0.086 ± 0.036 m (max 0.153) | 0.095 ± 0.045 m (max 0.159) | 0.064 ± 0.026 m (max 0.109) |
| WP2 | (-3, -3, 2.5) | 0.048 ± 0.020 m (max 0.076) | 0.083 ± 0.031 m (max 0.125) | 0.114 ± 0.038 m (max 0.179) | 0.064 ± 0.031 m (max 0.113) |
| WP3 | (-3, 0, 2) | 0.059 ± 0.024 m (max 0.108) | 0.058 ± 0.034 m (max 0.118) | 0.069 ± 0.042 m (max 0.140) | 0.052 ± 0.026 m (max 0.096) |
| WP4 | (1, 0, 1.5) | 0.074 ± 0.029 m (max 0.115) | 0.090 ± 0.028 m (max 0.130) | 0.111 ± 0.032 m (max 0.151) | 0.072 ± 0.018 m (max 0.106) |

## Marker hold (true, camera to marker, mean over each run's 5 s hold)

| Quantity | Tolerance | Mean ± std across runs (worst run) | Worst single sample |
| --- | --- | --- | --- |
| Range (target 1.00 m) | ±0.10 m | 0.981 ± 0.034 m (max 1.042) | 0.998 ± 0.078 m (max 1.086) |
| Lateral offset | ±0.15 m | -0.000 ± 0.021 m (max 0.036) | 0.013 ± 0.089 m (max -0.124) |
| Height error | ±0.10 m | 0.001 ± 0.010 m (max 0.020) | -0.002 ± 0.014 m (max 0.025) |
| Bearing | ±5° | -0.39 ± 0.34 ° (max -0.84) | -1.02 ± 0.95 ° (max -1.91) |

Drone's own range estimate during the hold: 0.990 ± 0.034 m (max 1.049) (vs true 0.981 ± 0.034 m (max 1.042)). Time from first sighting to settled: 14.8 ± 2.8 s (max 20.3). Hold restarts: 2.

![paths](paths.png)

![hold](hold.png)

![waypoints](waypoint_errors.png)
