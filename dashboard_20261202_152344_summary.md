# Session dashboard_20261202_152344 — summary

Franka Dashboard V18 · session start 2026-12-02 15:23:44 · updated 2026-12-02 15:28:12 · robot 172.16.0.2

## Overview

| Metric | Value |
|---|---|
| Parts handled (sort + measure only) | 4 (sort 4, measure only 0) |
| Sorted into a container | 4 |
| … with bench contact | 4/4 (100 %) |
| Holder empty (no grasp) | 0 |
| Lost at bench / error / stopped | 0 / 0 / 0 |
| Dry runs (not in the results) | 0 |
| Bench test (simulated, V18): works / defective → reject | 1 / 2 |

## Cycle time (sorted parts)

| | mean | sd | median | min | max |
|---|---|---|---|---|---|
| Cycle time [s] | 52.5 | 17.6 | 60.6 | 26.2 | 62.6 |

Throughput: **69 parts/h** from the mean cycle time · 58 parts/h over the session (first start → last end, incl. pauses)

## Time per step (sorted parts)

| Step | mean [s] | sd [s] | share of the cycle |
|---|---|---|---|
| Open | 0.49 | 0.19 | 1 % |
| To holder | 3.97 | 0.00 | 8 % |
| Grasp | 3.13 | 0.38 | 6 % |
| Lift & to weigh spot | 5.67 | 0.02 | 11 % |
| Weigh | 2.02 | 0.03 | 4 % |
| Classify | 0.00 | 0.00 | 0 % |
| To bench | 5.10 | 0.24 | 10 % |
| Lower onto bench | 5.68 | 0.98 | 11 % |
| Open at bench | 2.87 | 0.38 | 5 % |
| Test | 10.00 | 0.00 | 19 % |
| Re-grasp | 4.67 | 0.36 | 9 % |
| Exit path | 2.77 | 0.30 | 5 % |
| To container | 3.81 | 0.35 | 7 % |
| Release | 2.86 | 0.23 | 5 % |
| Home | 7.21 | 1.75 | 14 % |

## Classification (parts with an 'Actual' label)

Accuracy **4/4 (100 %)** · macro F1 1.00 · HDDs classified as SSD: 0

| Actual ↓ / Decision → | SSD | HDD 2.5″ | HDD 3.5″ | Reject | No grasp | Recall |
|---|---|---|---|---|---|---|
| SSD | 2 | 0 | 0 | 0 | 0 | 100 % |
| HDD 3.5″ | 0 | 0 | 1 | 0 | 0 | 100 % |
| Other | 0 | 0 | 0 | 1 | 0 | 100 % |

## Measurements

| Group | n | mass [g] mean ± sd (min–max) | width [mm] mean ± sd (min–max) |
|---|---|---|---|
| Decision SSD | 2 | 45.1 ± 5.1 (42–49) | 6.64 ± 0.05 (6.6–6.7) |
| Decision HDD 3.5″ | 1 | 608.1 ± 0.0 (608–608) | 28.20 ± 0.00 (28.2–28.2) |
| Decision Reject | 1 | 26.9 ± 0.0 (27–27) | 22.17 ± 0.00 (22.2–22.2) |
| Actual SSD | 2 | 45.1 ± 5.1 (42–49) | 6.64 ± 0.05 (6.6–6.7) |
| Actual HDD 3.5″ | 1 | 608.1 ± 0.0 (608–608) | 28.20 ± 0.00 (28.2–28.2) |
| Actual Other | 1 | 26.9 ± 0.0 (27–27) | 22.17 ± 0.00 (22.2–22.2) |

Force noise while weighing (max σ of tare/load): mean 0.054 N, max 0.054 N

## Interventions & events

| Event | Count |
|---|---|
| STOP pressed | 0 |
| Restart in the worker view | 0 |
| … part put back into the holder after a restart | 0 |
| Recover errors (manual) | 0 |
| Automatic recovery after an error | 0 |
| Bench 'Continue' (worker confirms the test) | 0 |
| Worker feedback 'correct' / 'wrong' | 0 / 0 |
| Auto mode started | 1 |
| Tare measurements (empty gripper at the weigh spot) | 0 |
| Robot connections | 0 |
| Warnings / errors in the log | 4 / 0 |

Unplanned interventions (STOP + Restart + Recover): **0** → 0.0 per 10 sorted parts

## Key settings (end of session — all settings are in the .log header)

speed 0.3 · home speed 0.2 · grasp force 50 N · weighing 1 s (settle 1 s, norm) at the weigh spot, tare stored (renewed after 30 min) · bench contact ≤ 40 g and ≤ 35 % of the part, descent 10 mm/s (impedance), gripper opened during the test, test 10 s · classifier: trained model (logistic regression C=100, trained 2026-11-24 on 48 drives, test accuracy 75%), SSD only from 60 % model probability · reject check on · taught exit path out of each bench · own way home from every container

## Files of this session

- `dashboard_20261202_152344.log` — full event log incl. debug details and settings header
- `dashboard_20261202_152344.csv` — one row per part
- `dashboard_20261202_152344_steps.csv` — start, end and duration of every step
- `dashboard_20261202_152344_weighing.csv` — raw force samples (tare / load)
- `dashboard_20261202_152344_bench.csv` — bench descent curve (descent vs. rest load)
