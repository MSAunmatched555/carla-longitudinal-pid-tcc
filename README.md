# Longitudinal Modeling and PID Speed Control in CARLA 0.8.4

Source code and 30 Hz closed-loop telemetry datasets for the undergraduate thesis (*Longitudinal Modeling and PID Speed Control for Autonomous Vehicles in the CARLA Simulator*), Control and Automation Engineering, Federal University of Ouro Preto (UFOP).

- **Author:** Matheus Silva Araújo
- **Advisor:** Prof. Dr. Caio Fernando Teixeira Portela

## Summary

This repository contains the discrete-time longitudinal PID speed controller (`controller2d.py`), the offline post-processing script (`analyze_pid.py`), and the 30 Hz ($\Delta t \approx 0.0333\text{ s}$) telemetry logs recorded on the closed `RaceTrack` circuit ($\approx 1,755.7\text{ m}$, reference speeds from $1.5$ to $22.22\text{ m/s}$). A fixed geometric steering routine is kept unchanged across all runs solely as an auxiliary lateral harness to isolate longitudinal control performance.

### Final Longitudinal PID Gains (Case 3)

| Parameter | Symbol | Value |
| :--- | :---: | :--- |
| Proportional gain | $K_p$ | $1.5\text{ s/m}$ |
| Integral gain | $K_i$ | $0.30\text{ m}^{-1}$ |
| Derivative gain | $K_d$ | $0.06\text{ s}^2/\text{m}$ |
| Integrator anti-windup limit | $I_{\max}$ | $4.0\text{ m}$ ($[-4.0,\; +4.0]\text{ m}$) |
| Pedal switching deadband | $\epsilon$ | $0$ |

## Offline Reproduction of Metrics and Figures

All summary tables (`controller_output/metrics_summary.csv`, `controller_output/metrics_summary.md`) and 300-DPI figures (`controller_output/figures/fig1_*.png` to `fig4_*.png`) can be generated directly from the included CSV datasets (`controller_output/pid_log_case1_P.csv`, `pid_log_case2_PI.csv`, `pid_log_case3_PID.csv`, and `controller_output/sweep_26_laps/`):

```bash
pip install -r requirements.txt
python analyze_pid.py
```

To compare specific runs from the 26-lap sensitivity sweep (`controller_output/sweep_26_laps/sweep_manifest.csv`):

```bash
python analyze_pid.py \
  "Case 3 (PID)=controller_output/pid_log_case3_PID.csv" \
  "Aggressive PID=controller_output/sweep_26_laps/A09.csv" \
  "High-Kd Filtered=controller_output/sweep_26_laps/B09.csv"
```

## CARLA 0.8.4 Closed-Loop Execution Note

Closed-loop execution requires the custom **CARLA 0.8.4** simulator build (including `/Game/Maps/RaceTrack` and the `Course1FinalProject` Python client) distributed with the *Introduction to Self-Driving Cars* course (University of Toronto / Coursera), which is not redistributed in this repository.

To run in closed loop on a local installation of that environment:
1. Copy `controller2d.py` into `PythonClient/Course1FinalProject/`, replacing the starter `controller2d.py`.
2. Start the server at 30 Hz synchronous fixed time step:
   ```text
   CarlaUE4.exe /Game/Maps/RaceTrack -windowed -carla-server -benchmark -fps=30
   ```
3. From `PythonClient/Course1FinalProject/`, run `python module_7.py --host 127.0.0.1` (telemetry is logged automatically to `controller_output/pid_log.csv`).
