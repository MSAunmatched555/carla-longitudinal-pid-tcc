#!/usr/bin/env python3
"""
Offline post-processing and figure generation for 30 Hz longitudinal PID telemetry.

Computes full-lap speed tracking and actuator smoothness metrics and exports
300-DPI comparison figures from CSV logs recorded by controller2d.py.

Usage:
  1) Default auto-discovery inside controller_output/:
       python analyze_pid.py

  2) Custom case comparison:
       python analyze_pid.py "Case 1 (P)=controller_output/pid_log_case1_P.csv" \
                             "Case 2 (PI)=controller_output/pid_log_case2_PI.csv" \
                             "Case 3 (PID)=controller_output/pid_log_case3_PID.csv"
"""

import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


OUTPUT_DIR = "controller_output"
FIGURES_DIR = os.path.join(OUTPUT_DIR, "figures")


def load_log(csv_path):
    """Load telemetry columns: t,v,v_ref,e_v,u_P,u_I,u_D,throttle,brake."""
    data = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    if data.ndim == 1:
        data = data[None, :]
    return {
        "t": data[:, 0],
        "v": data[:, 1],
        "v_ref": data[:, 2],
        "e_v": data[:, 3],
        "u_P": data[:, 4],
        "u_I": data[:, 5],
        "u_D": data[:, 6],
        "throttle": data[:, 7],
        "brake": data[:, 8],
    }


def compute_metrics(d):
    """Compute full-lap tracking and actuation smoothness metrics."""
    t = d["t"]
    v = d["v"]
    v_ref = d["v_ref"]
    e_v = d["e_v"]
    thr = d["throttle"]
    brk = d["brake"]

    dt = np.diff(t)
    valid = dt > 1e-4
    dthr_dt = np.diff(thr)[valid] / dt[valid]
    dbrk_dt = np.diff(brk)[valid] / dt[valid]

    high_mask = v_ref >= 18.0
    mean_ev_high = float(np.mean(e_v[high_mask])) if np.any(high_mask) else float("nan")

    return {
        "samples": int(len(t)),
        "duration_s": float(t[-1]),
        "rmse_v": float(np.sqrt(np.mean(e_v ** 2))),
        "mae_v": float(np.mean(np.abs(e_v))),
        "max_abs_ev": float(np.max(np.abs(e_v))),
        "mean_ev_high_v": mean_ev_high,
        "max_overshoot": float(np.max(v - v_ref)),
        "rms_dthr_dt": float(np.sqrt(np.mean(dthr_dt ** 2))) if len(dthr_dt) else 0.0,
        "rms_dbrk_dt": float(np.sqrt(np.mean(dbrk_dt ** 2))) if len(dbrk_dt) else 0.0,
    }


def discover_cases(argv):
    """Parse CLI 'Label=path' arguments or auto-discover default logs in controller_output/."""
    cases = []
    if len(argv) > 1:
        for arg in argv[1:]:
            if "=" in arg:
                label, path = arg.split("=", 1)
            else:
                path = arg
                label = os.path.splitext(os.path.basename(path))[0]
            if not os.path.exists(path):
                raise FileNotFoundError("Log file not found: %s" % path)
            cases.append((label.strip(), path.strip()))
        return cases

    defaults = [
        ("Case 1 (P)", os.path.join(OUTPUT_DIR, "pid_log_case1_P.csv")),
        ("Case 2 (PI)", os.path.join(OUTPUT_DIR, "pid_log_case2_PI.csv")),
        ("Case 2 (PD)", os.path.join(OUTPUT_DIR, "pid_log_case2_PD.csv")),
        ("Case 3 (PID)", os.path.join(OUTPUT_DIR, "pid_log_case3_PID.csv")),
    ]
    for label, path in defaults:
        if os.path.exists(path):
            cases.append((label, path))

    if not cases:
        single = os.path.join(OUTPUT_DIR, "pid_log.csv")
        if os.path.exists(single):
            cases.append(("Current Run (pid_log)", single))
        else:
            raise FileNotFoundError(
                "No pid_log*.csv found in '%s'. Run a lap first." % OUTPUT_DIR
            )
    return cases


def save_summary_tables(rows):
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    csv_out = os.path.join(OUTPUT_DIR, "metrics_summary.csv")
    headers = [
        "Case", "Samples", "Duration_s",
        "RMSE_v_ms", "MAE_v_ms", "Max_Abs_ev_ms",
        "Mean_ev_HighV_ms", "Max_Overshoot_ms",
        "RMS_dThr_dt", "RMS_dBrk_dt",
    ]
    with open(csv_out, "w") as f:
        f.write(",".join(headers) + "\n")
        for label, m in rows:
            f.write(
                "%s,%d,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n"
                % (
                    label, m["samples"], m["duration_s"],
                    m["rmse_v"], m["mae_v"], m["max_abs_ev"],
                    m["mean_ev_high_v"], m["max_overshoot"],
                    m["rms_dthr_dt"], m["rms_dbrk_dt"],
                )
            )

    md_out = os.path.join(OUTPUT_DIR, "metrics_summary.md")
    lines = [
        "| Case | Duration (s) | RMSE_v (m/s) | MAE_v (m/s) | \\|e_v\\|_max (m/s) | Mean e_v (v_ref>=18) | Max Overshoot (m/s) | RMS(du_thr/dt) | RMS(du_brk/dt) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for label, m in rows:
        lines.append(
            "| %s | %.2f | %.4f | %.4f | %.4f | %+.4f | %+.4f | %.4f | %.4f |"
            % (
                label, m["duration_s"], m["rmse_v"], m["mae_v"],
                m["max_abs_ev"], m["mean_ev_high_v"], m["max_overshoot"],
                m["rms_dthr_dt"], m["rms_dbrk_dt"],
            )
        )
    table_text = "\n".join(lines) + "\n"
    with open(md_out, "w") as f:
        f.write("# Longitudinal PID Metrics Summary\n\n" + table_text)

    print("\n=== Longitudinal PID Metrics Summary ===\n")
    print(table_text)
    print("Saved tables: %s, %s" % (csv_out, md_out))


def generate_plots(loaded_cases, metrics_rows):
    os.makedirs(FIGURES_DIR, exist_ok=True)
    plt.rcParams.update({
        "font.size": 10,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "legend.framealpha": 0.9,
    })

    # Speed tracking and instantaneous speed error (km/h)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    ref_d = loaded_cases[-1][1]
    ax1.plot(ref_d["t"], ref_d["v_ref"] * 3.6, "k--", linewidth=1.6, label="Reference (v_ref)")
    for label, d in loaded_cases:
        ax1.plot(d["t"], d["v"] * 3.6, linewidth=1.3, label=label)
        ax2.plot(d["t"], d["e_v"] * 3.6, linewidth=1.1, label=label)
    ax1.set_ylabel("Speed (km/h)")
    ax1.set_title("Longitudinal Speed Tracking Comparison — CARLA RaceTrack (30 Hz)")
    ax1.legend(loc="lower right")
    ax2.axhline(0.0, color="k", linestyle=":", linewidth=1.0)
    ax2.set_xlabel("Simulation Time (s)")
    ax2.set_ylabel("Speed Error e_v (km/h)")
    ax2.legend(loc="upper right")
    fig.tight_layout()
    fig1_path = os.path.join(FIGURES_DIR, "fig1_speed_comparison.png")
    fig.savefig(fig1_path, dpi=300)
    plt.close(fig)

    # Normalized throttle and brake commands
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 5.8), sharex=True)
    for label, d in loaded_cases:
        ax1.plot(d["t"], d["throttle"], linewidth=1.0, alpha=0.85, label=label)
        ax2.plot(d["t"], d["brake"], linewidth=1.0, alpha=0.85, label=label)
    ax1.set_ylabel("Throttle [0, 1]")
    ax1.set_ylim(-0.05, 1.08)
    ax1.set_title("Longitudinal Actuator Commands (Throttle & Brake)")
    ax1.legend(loc="upper right")
    ax2.set_xlabel("Simulation Time (s)")
    ax2.set_ylabel("Brake [0, 1]")
    ax2.set_ylim(-0.05, 1.08)
    ax2.legend(loc="upper right")
    fig.tight_layout()
    fig2_path = os.path.join(FIGURES_DIR, "fig2_pedals_comparison.png")
    fig.savefig(fig2_path, dpi=300)
    plt.close(fig)

    # P, I, and D term decomposition for the final evaluated case
    final_label, fd = loaded_cases[-1]
    fig, ax = plt.subplots(figsize=(10, 4.2))
    ax.plot(fd["t"], fd["u_P"], linewidth=1.1, label="u_P (Proportional)")
    ax.plot(fd["t"], fd["u_I"], linewidth=1.4, label="u_I (Integral)")
    ax.plot(fd["t"], fd["u_D"], linewidth=0.9, alpha=0.85, label="u_D (Derivative)")
    ax.axhline(0.0, color="k", linestyle=":", linewidth=0.9)
    ax.set_xlabel("Simulation Time (s)")
    ax.set_ylabel("Control Contribution (dimensionless)")
    ax.set_title("PID Action Decomposition — %s" % final_label)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig3_path = os.path.join(FIGURES_DIR, "fig3_pid_decomposition.png")
    fig.savefig(fig3_path, dpi=300)
    plt.close(fig)

    # Summary bar chart: RMSE_v, MAE_v, and RMS(du_thr/dt)
    labels = [r[0] for r in metrics_rows]
    rmse_vals = [r[1]["rmse_v"] for r in metrics_rows]
    mae_vals = [r[1]["mae_v"] for r in metrics_rows]
    dthr_vals = [r[1]["rms_dthr_dt"] for r in metrics_rows]

    x = np.arange(len(labels))
    w = 0.25
    fig, ax = plt.subplots(figsize=(9, 4.5))
    b1 = ax.bar(x - w, rmse_vals, w, label="RMSE_v (m/s)")
    b2 = ax.bar(x, mae_vals, w, label="MAE_v (m/s)")
    b3 = ax.bar(x + w, dthr_vals, w, label="RMS(du_thr/dt) (1/s)")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.annotate(
                "%.3f" % h,
                xy=(bar.get_x() + bar.get_width() / 2.0, h),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=8,
            )
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Metric Value")
    ax.set_title("Tracking Accuracy vs. Throttle Smoothness Across Cases")
    ax.legend()
    fig.tight_layout()
    fig4_path = os.path.join(FIGURES_DIR, "fig4_metrics_bars.png")
    fig.savefig(fig4_path, dpi=300)
    plt.close(fig)

    print(
        "Saved figures (300 DPI):\n  - %s\n  - %s\n  - %s\n  - %s"
        % (fig1_path, fig2_path, fig3_path, fig4_path)
    )


def main():
    cases = discover_cases(sys.argv)
    loaded_cases = []
    metrics_rows = []
    for label, path in cases:
        d = load_log(path)
        m = compute_metrics(d)
        loaded_cases.append((label, d))
        metrics_rows.append((label, m))
    save_summary_tables(metrics_rows)
    generate_plots(loaded_cases, metrics_rows)


if __name__ == "__main__":
    main()
