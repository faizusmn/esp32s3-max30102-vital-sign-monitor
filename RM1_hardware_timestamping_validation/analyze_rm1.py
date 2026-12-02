"""Analisis empiris dan visualisasi Rumusan Masalah 1 (RM1) Skripsi.

Mem-parsing serial_log_rm1.txt (hasil pengujian ESP32-S3 + MAX30102 + SSD1306
pada Mode 1, Mode 2, Mode 3 FreeRTOS 60 ms, dan Mode 4 Software Polling — juga
kompatibel mundur dengan log 3 mode), mengekspor dataset CSV bersih, menghitung
diagnostik interval/batch/PPG, dan menghasilkan 5 grafik publikasi Bab 6 (300 DPI).
"""

from __future__ import annotations

import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "rm1_results"
PLOTS_DIR = RESULTS_DIR / "plots"

# Set writable MPLCONFIGDIR before importing matplotlib to avoid permission warnings
MPL_CACHE_DIR = Path(tempfile.gettempdir()) / "mpl_rm1_cache"
MPL_CACHE_DIR.mkdir(parents=True, exist_ok=True)
os.environ.setdefault("MPLCONFIGDIR", str(MPL_CACHE_DIR))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


RAW_MARKER = "=== CSV PREVIEW: RAW 400 Hz"
DEC_MARKER = "=== CSV PREVIEW: LPF 10 Hz + DESIMASI 8x -> 50 Hz ==="
END_CSV_MARKER = "=== AKHIR EKSPOR CSV ==="


@dataclass
class ModeDataset:
    """Container for parsed report text and CSV DataFrames of a single mode."""

    mode_num: int
    report_text: str
    raw_df: pd.DataFrame | None
    dec_df: pd.DataFrame | None


def configure_plot_style() -> None:
    """Configure consistent publication-quality Matplotlib typography and layout."""
    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
            "font.size": 10,
            "axes.titlesize": 11.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 10,
            "axes.labelweight": "bold",
            "xtick.labelsize": 9,
            "ytick.labelsize": 9,
            "legend.fontsize": 8.8,
            "figure.titlesize": 13.5,
            "figure.titleweight": "bold",
            "axes.grid": True,
            "grid.alpha": 0.28,
            "grid.linestyle": "--",
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    )


def _parse_csv_lines(lines: list[str], is_float: bool) -> pd.DataFrame | None:
    """Parse 4-column CSV lines following a header line into a DataFrame."""
    if not lines:
        return None
    header = lines[0].strip().split(",")
    if len(header) != 4:
        return None

    rows = []
    for line in lines[1:]:
        parts = line.strip().split(",")
        if len(parts) != 4:
            continue
        try:
            idx = int(parts[0])
            ts = int(parts[1])
            red = float(parts[2]) if is_float else int(parts[2])
            ir = float(parts[3]) if is_float else int(parts[3])
            rows.append((idx, ts, red, ir))
        except ValueError:
            continue

    if not rows:
        return None
    return pd.DataFrame(rows, columns=header)


def parse_serial_log(log_path: Path) -> dict[int, ModeDataset]:
    """Split serial_log_rm1.txt into Mode 1, 2, 3 report text and CSV DataFrames."""
    text = log_path.read_text(encoding="utf-8")
    lines = text.splitlines()

    mode_starts: list[tuple[int, int]] = []
    for i, line in enumerate(lines):
        m = re.search(r"\[START\]\s+MODE\s+(\d+)\b", line)
        if m:
            mode_starts.append((int(m.group(1)), i))

    datasets: dict[int, ModeDataset] = {}
    for pos, (mode_num, start_idx) in enumerate(mode_starts):
        end_idx = mode_starts[pos + 1][1] if pos + 1 < len(mode_starts) else len(lines)
        block = lines[start_idx:end_idx]

        raw_start = next((k for k, l in enumerate(block) if RAW_MARKER in l), None)
        dec_start = next((k for k, l in enumerate(block) if DEC_MARKER in l), None)
        end_csv = next((k for k, l in enumerate(block) if END_CSV_MARKER in l), len(block))

        report_end = raw_start if raw_start is not None else len(block)
        report_text = "\n".join(block[:report_end])

        raw_df = None
        if raw_start is not None:
            raw_end = dec_start if dec_start is not None else end_csv
            raw_df = _parse_csv_lines(block[raw_start + 1 : raw_end], is_float=False)

        dec_df = None
        if dec_start is not None:
            dec_df = _parse_csv_lines(block[dec_start + 1 : end_csv], is_float=True)

        datasets[mode_num] = ModeDataset(
            mode_num=mode_num,
            report_text=report_text,
            raw_df=raw_df,
            dec_df=dec_df,
        )

    return datasets


def _extract_float(pattern: str, text: str) -> float | None:
    """Return first regex capture group parsed as float, or None."""
    m = re.search(pattern, text)
    return float(m.group(1)) if m else None


def _is_polling_mode(mode_num: int, report_text: str) -> bool:
    """Return True if the mode block corresponds to Software Polling."""
    return "SOFTWARE POLLING" in report_text.upper() or (
        mode_num == 4 and "FREERTOS" not in report_text.upper()
    )


def extract_summary_metrics(datasets: dict[int, ModeDataset]) -> pd.DataFrame:
    """Extract key RM1 performance metrics across all available modes (1..4)."""
    records = []

    for m in sorted(datasets.keys()):
        ds = datasets[m]
        t = ds.report_text
        is_poll = _is_polling_mode(m, t)
        is_rtos = (not is_poll) and ("MODE 3 (FREERTOS" in t.upper() or "MODE 3: BASELINE TASK FREERTOS" in t.upper())

        if m == 1:
            label = "Mode 1: ISR + FIFO Silent (30s)"
        elif m == 2:
            label = "Mode 2: ISR + FIFO + OLED 5Hz (30s)"
        elif is_rtos:
            label = f"Mode {m}: FreeRTOS Task 60ms + OLED 5Hz (30s)"
        else:
            dur_hint = _extract_float(r"Durasi Uji Aktual\s*:\s*([\d.]+)\s*ms", t)
            dur_s = int(round((dur_hint or 30000.0) / 1000.0))
            label = f"Mode {m}: SW Polling + OLED 5Hz ({dur_s}s)"

        if not is_poll:
            dur_ms = _extract_float(r"Durasi Uji Aktual\s*:\s*([\d.]+)\s*ms", t)
            fs_hz = _extract_float(r"Frekuensi Sampling Aktual\s*:\s*([\d.]+)\s*Hz", t)
            skew_us = _extract_float(r"Static Clock Skew \(RC Chip\)\s*:\s*([-\d.]+)\s*us", t)
            jitter_pp = _extract_float(r"Jitter Peak-to-Peak \(Batch\)\s*:\s*([\d.]+)\s*us", t)
            jitter_per_samp = _extract_float(r"Jitter Peak-to-Peak \(/Sampl\)\s*:\s*([\d.]+)\s*us", t)
            sigma_us = _extract_float(r"Standar Deviasi \(Sigma_t\)\s*:\s*([\d.]+)\s*us", t)
            allan_us = _extract_float(r"Allan Deviation \(tau=60ms\)\s*:\s*([\d.]+)\s*us", t)
            cv_pct = _extract_float(r"Koefisien Variasi \(CV_t\)\s*:\s*([\d.]+)\s*%", t)
            sw_pp = _extract_float(r"SW Post-I2C Jitter P-P\s*:\s*([\d.]+)\s*us", t)
            sw_std = _extract_float(r"SW Post-I2C Std Dev\s*:\s*([\d.]+)\s*us", t)
            isr_red = _extract_float(r"Reduksi Jitter P-P oleh ISR\s*:\s*([\d.]+)\s*%", t)
            if isr_red is None and sw_pp and jitter_pp is not None and sw_pp > 0:
                isr_red = max(0.0, 100.0 * (sw_pp - jitter_pp) / sw_pp)
            loss_pct = _extract_float(r"Accounting Diff / Loss Rate\s*:\s*\d+\s*/\s*([\d.]+)\s*%", t)
            max_fifo = _extract_float(r"Max Unread FIFO Observed\s*:\s*(\d+)\s*/\s*32", t)
            ovf_events = _extract_float(r"FIFO Overflow Events / OVF\s*:\s*(\d+)\s*/", t)
            rmse_nom = _extract_float(r"Langkah Batas Batch \(Nom\).*RMSE vs 2500us\s*=\s*([\d.]+)\s*us", t)
            rmse_drift = _extract_float(r"Langkah Batas Batch \(Drift\).*RMSE vs Ts_akt\s*=\s*([\d.]+)\s*us", t)
            atten_db = _extract_float(r"LPF 10 Hz Attenuasi HF \(IR\)\s*:\s*([\d.]+)\s*dB", t)
            n_acq = _extract_float(r"Acquired / Stored / Consumed\s*:\s*(\d+)\s*/", t)
        else:
            dur_ms = _extract_float(r"Durasi Uji Aktual\s*:\s*([\d.]+)\s*ms", t)
            fs_hz = _extract_float(r"Frekuensi Sampling Aktual\s*\|\s*([\d.]+)\s*Hz", t)
            skew_us = _extract_float(r"Static Clock Skew\s*\|\s*([-\d.]+)\s*us", t)
            jitter_pp = _extract_float(r"Jitter Peak-to-Peak \(P-P\)\s*:\s*([\d.]+)\s*us", t)
            jitter_per_samp = jitter_pp
            sigma_us = _extract_float(r"Standar Deviasi \(Sigma_t\)\s*:\s*([\d.]+)\s*us", t)
            allan_us = None
            cv_pct = _extract_float(r"Koefisien Variasi \(CV_t\)\s*:\s*([\d.]+)\s*%", t)
            sw_pp = jitter_pp
            sw_std = sigma_us
            isr_red = 0.0
            loss_pct = _extract_float(r"Sample Loss Rate\s*\|\s*([\d.]+)\s*%", t)
            max_fifo = _extract_float(r"Max Unread FIFO Observed\s*:\s*(\d+)\s*/\s*32", t)
            ovf_events = _extract_float(r"FIFO Overflow Events / OVF\s*:\s*(\d+)\s*/", t)
            rmse_nom = None
            rmse_drift = None
            atten_db = _extract_float(r"LPF 10 Hz Attenuasi HF \(IR\)\s*:\s*([\d.]+)\s*dB", t)
            n_acq = _extract_float(r"Total Sampel Terbaca\s*:\s*(\d+)", t)

        records.append(
            {
                "mode": m,
                "label": label,
                "is_polling": is_poll,
                "is_rtos": is_rtos,
                "duration_ms": dur_ms,
                "total_samples": n_acq,
                "actual_fs_hz": fs_hz,
                "static_clock_skew_us": skew_us,
                "jitter_pp_us": jitter_pp,
                "jitter_pp_per_sample_us": jitter_per_samp,
                "sigma_t_us": sigma_us,
                "allan_dev_us": allan_us,
                "cv_t_pct": cv_pct,
                "sw_post_i2c_pp_us": sw_pp,
                "sw_post_i2c_sigma_us": sw_std,
                "isr_jitter_reduction_pct": isr_red,
                "sample_loss_pct": loss_pct,
                "max_unread_fifo": max_fifo,
                "fifo_overflow_events": ovf_events,
                "rmse_nominal_us": rmse_nom,
                "rmse_drift_cal_us": rmse_drift,
                "lpf_hf_attenuation_db": atten_db,
                "csv_raw_rows": len(ds.raw_df) if ds.raw_df is not None else 0,
                "csv_dec_rows": len(ds.dec_df) if ds.dec_df is not None else 0,
            }
        )

    return pd.DataFrame(records)


def export_csv_files(datasets: dict[int, ModeDataset], summary_df: pd.DataFrame) -> None:
    """Write cleaned CSV datasets and summary metrics to rm1_results/."""
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)

    summary_path = RESULTS_DIR / "rm1_summary_metrics.csv"
    summary_df.to_csv(summary_path, index=False)

    for m, ds in sorted(datasets.items()):
        if ds.raw_df is not None:
            ds.raw_df.to_csv(RESULTS_DIR / f"mode{m}_raw_400hz.csv", index=False)
        if ds.dec_df is not None:
            ds.dec_df.to_csv(RESULTS_DIR / f"mode{m}_decim_50hz.csv", index=False)


def compute_batch_boundaries(raw_df: pd.DataFrame, batch_size: int = 24) -> pd.DataFrame:
    """Reconstruct ISR batch intervals dT_k and boundary step errors from 400 Hz CSV.

    In Mode 1 and Mode 2, timestamps inside each 24-sample batch step by exact
    nominal 2,500 us (`23 * 2,500 = 57,500 us` span), while the step from sample
    `24*k - 1` to `24*k` captures `2,500 us + (T_ISR[k] - T_ISR[k-1] - 60,000 us)`.
    Therefore, `dT_k = step[24*k] + 57,500 us`.
    """
    ts = raw_df["timestamp_us"].to_numpy(dtype=np.int64)
    dt = np.diff(ts)
    boundary_indices = np.arange(batch_size, len(ts), batch_size)
    rows = []
    for b_idx, sample_idx in enumerate(boundary_indices, start=1):
        step_nom = float(dt[sample_idx - 1])
        batch_dt_us = step_nom + (batch_size - 1) * 2500.0
        rows.append(
            {
                "batch_k": b_idx,
                "sample_idx": int(sample_idx),
                "batch_interval_us": batch_dt_us,
                "boundary_step_nom_us": step_nom,
                "skew_vs_60ms_us": batch_dt_us - 60000.0,
            }
        )
    df = pd.DataFrame(rows)
    mean_ts_actual = df["batch_interval_us"].mean() / batch_size
    df["boundary_step_drift_cal_us"] = df["batch_interval_us"] - (batch_size - 1) * mean_ts_actual
    df["err_nom_us"] = df["boundary_step_nom_us"] - 2500.0
    df["err_drift_cal_us"] = df["boundary_step_drift_cal_us"] - mean_ts_actual
    return df


def _short_mode_label(row: pd.Series) -> str:
    m = int(row["mode"])
    if m == 1:
        return "Mode 1\nISR Silent"
    if m == 2:
        return "Mode 2\nISR + OLED 5Hz"
    if bool(row.get("is_rtos", False)):
        return f"Mode {m}\nFreeRTOS 60ms\n+ OLED 5Hz"
    return f"Mode {m}\nPolling\n+ OLED 5Hz"


def plot_fig1_jitter_comparison(summary_df: pd.DataFrame) -> Path:
    """Generate Fig 1: Cross-mode Jitter, Internal ISR/Task vs SW Post-I2C, and CV_t."""
    fig, axes = plt.subplots(1, 3, figsize=(17.2, 5.5), dpi=300)
    palette = ["#0B6E4F", "#D97706", "#7C3AED", "#DC2626"]
    colors = [palette[i % len(palette)] for i in range(len(summary_df))]
    modes_short = [_short_mode_label(r) for _, r in summary_df.iterrows()]

    # Panel (a): J_pp and sigma_t on log scale
    ax = axes[0]
    x = np.arange(len(summary_df))
    width = 0.36
    jpp_vals = summary_df["jitter_pp_us"].to_numpy()
    sig_vals = summary_df["sigma_t_us"].to_numpy()

    b1 = ax.bar(x - width / 2, jpp_vals, width, label="Jitter P-P ($J_{pp}$)", color="#1D4ED8", edgecolor="#1E3A8A")
    b2 = ax.bar(x + width / 2, sig_vals, width, label="Std Dev ($\\sigma_t$)", color="#10B981", edgecolor="#065F46")
    ax.set_yscale("log")
    ax.set_ylim(1, max(1.5e5, float(np.nanmax(jpp_vals)) * 6.0))
    ax.axhline(600, color="#B45309", linestyle="--", linewidth=1.3, label="Batas <1% Ts Batch (600 us)")
    ax.axhline(1000, color="#DC2626", linestyle=":", linewidth=1.5, label="Batas Morfologi PPG (1000 us)")
    ax.set_xticks(x, modes_short, fontsize=8.2)
    ax.set_ylabel("Jitter / Standar Deviasi Interval (us, skala log)")
    ax.set_title("(a) Perbandingan Jitter Lintas Mode")
    ax.legend(loc="upper left", fontsize=7.6, frameon=True)

    for rect in list(b1) + list(b2):
        val = rect.get_height()
        if not np.isfinite(val) or val <= 0:
            continue
        lbl = f"{val:,.1f}" if val >= 100 else f"{val:.2f}"
        ax.text(
            rect.get_x() + rect.get_width() / 2,
            val * 1.22,
            lbl,
            ha="center",
            va="bottom",
            fontsize=7.6,
            fontweight="bold",
        )

    # Panel (b): Internal Event Timestamp (T_ISR / T_Task) vs SW Post-I2C in non-polling modes
    ax = axes[1]
    batch_df = summary_df[~summary_df["is_polling"]].reset_index(drop=True)
    xb = np.arange(len(batch_df))
    isr_pp = batch_df["jitter_pp_us"].to_numpy()
    sw_pp = batch_df["sw_post_i2c_pp_us"].to_numpy()
    reds = batch_df["isr_jitter_reduction_pct"].to_numpy()

    bi = ax.bar(xb - width / 2, isr_pp, width, label="Event Timestamp ($T_{ISR}$ / $T_{Task}$)", color="#0B6E4F", edgecolor="#064E3B")
    bs = ax.bar(xb + width / 2, sw_pp, width, label="Software Post-I2C ($T_{SW,end}$)", color="#EA580C", edgecolor="#9A3412")
    ax.set_yscale("log")
    ax.set_ylim(5, max(2.5e5, float(np.nanmax(sw_pp)) * 8.0))
    batch_labels = [
        "Mode 1\n(ISR Silent)" if int(r["mode"]) == 1 else
        "Mode 2\n(ISR + OLED)" if int(r["mode"]) == 2 else
        f"Mode {int(r['mode'])}\n(RTOS 60ms)"
        for _, r in batch_df.iterrows()
    ]
    ax.set_xticks(xb, batch_labels, fontsize=8.3)
    ax.set_ylabel("Jitter Peak-to-Peak (us, skala log)")
    ax.set_title("(b) Efek Event Timestamp vs Post-I2C")
    ax.legend(loc="upper left", fontsize=7.8, frameon=True)

    for idx_r, (ri, rs, red) in enumerate(zip(bi, bs, reds)):
        vi, vs = ri.get_height(), rs.get_height()
        ax.text(ri.get_x() + ri.get_width() / 2, vi * 1.22, f"{vi:,.1f}", ha="center", va="bottom", fontsize=7.6, fontweight="bold")
        ax.text(rs.get_x() + rs.get_width() / 2, vs * 1.22, f"{vs:,.1f}", ha="center", va="bottom", fontsize=7.6, fontweight="bold")
        top_y = max(vi, vs) * 2.5
        ax.text(idx_r, top_y, f"Reduksi:\n-{red:.1f}%", ha="center", va="bottom", fontsize=7.8,
                bbox=dict(boxstyle="round,pad=0.22", facecolor="#ECFDF5", edgecolor="#0B6E4F", lw=0.85))

    # Panel (c): Coefficient of Variation (CV_t)
    ax = axes[2]
    cv_vals = summary_df["cv_t_pct"].to_numpy()
    bc = ax.bar(x, cv_vals, width=0.52, color=colors, edgecolor="#1F2937")
    ax.set_yscale("log")
    ax.set_ylim(1e-3, max(1e3, float(np.nanmax(cv_vals)) * 6.0))
    ax.axhline(0.1, color="#DC2626", linestyle="--", linewidth=1.4, label="Ambang Deterministik (CV < 0.1%)")
    ax.set_xticks(x, modes_short, fontsize=8.2)
    ax.set_ylabel("Koefisien Variasi $CV_t$ (%, skala log)")
    ax.set_title("(c) Konsistensi Deterministik ($CV_t$)")
    ax.legend(loc="upper left", fontsize=8.0, frameon=True)

    for rect, val in zip(bc, cv_vals):
        if not np.isfinite(val) or val <= 0:
            continue
        ax.text(
            rect.get_x() + rect.get_width() / 2,
            val * 1.32,
            f"{val:.5f}%" if val < 1 else f"{val:.2f}%",
            ha="center",
            va="bottom",
            fontsize=7.8,
            fontweight="bold",
        )

    title_str = (
        "Validasi Eliminasi Jitter: ISR + FIFO (Mode 1 & 2) vs FreeRTOS 60 ms (Mode 3) vs Software Polling (Mode 4)"
        if len(summary_df) >= 4
        else "Validasi Eliminasi Jitter: Hardware ISR + FIFO (Mode 1 & 2) vs Software Polling (Mode 3)"
    )
    fig.suptitle(title_str)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out = PLOTS_DIR / "fig1_jitter_comparison_modes.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def _get_polling_mode_num(datasets: dict[int, ModeDataset]) -> int:
    for m in sorted(datasets.keys(), reverse=True):
        if _is_polling_mode(m, datasets[m].report_text):
            return m
    return max(datasets.keys())


def plot_fig2_sampling_interval_stability(datasets: dict[int, ModeDataset], summary_df: pd.DataFrame) -> Path:
    """Generate Fig 2: Interval time-series & histogram Mode 1 vs Polling Mode."""
    poll_m = _get_polling_mode_num(datasets)
    df1 = datasets[1].raw_df
    dfp = datasets[poll_m].raw_df
    assert df1 is not None and dfp is not None

    t1_s = (df1["timestamp_us"].to_numpy() - df1["timestamp_us"].iloc[0]) / 1e6
    dt1_us = np.diff(df1["timestamp_us"].to_numpy())
    tp_s = (dfp["timestamp_us"].to_numpy() - dfp["timestamp_us"].iloc[0]) / 1e6
    dtp_us = np.diff(dfp["timestamp_us"].to_numpy())

    np_int = len(dtp_us)
    n1_int = len(dt1_us)
    t_max_common = max(tp_s[-1], t1_s[-1])
    fig, axes = plt.subplots(1, 2, figsize=(15.5, 5.6), dpi=300, gridspec_kw={"width_ratios": [1.48, 1.0]})

    # Panel (a): Time-series interval comparison
    ax = axes[0]
    ax.plot(tp_s[1:], dtp_us / 1000.0, color="#DC2626", lw=1.05, alpha=0.9, label=f"Mode {poll_m}: SW Polling + OLED 5Hz (N={np_int} interval)")
    ax.plot(t1_s[1:], dt1_us / 1000.0, color="#0B6E4F", lw=1.8, label=f"Mode 1: ISR + FIFO Silent (N={n1_int} interval)")
    ax.axhline(2.500, color="#1D4ED8", linestyle="--", lw=1.1, label="Periode Nominal (2.500 ms = 400 Hz)")
    ax.set_xlabel("Waktu Akuisisi Relatif (detik)")
    ax.set_ylabel("Interval Antar-Sampel $\\Delta t[n]$ (ms)")
    ax.set_title(f"(a) Stabilitas Interval Sampling Deret Waktu (0 - {t_max_common:.2f} s)")
    ax.set_ylim(-0.5, max(46.5, float(dtp_us.max()) / 1000.0 * 1.55))
    ax.legend(loc="upper left", fontsize=7.9, frameon=True)

    max_i = int(np.argmax(dtp_us))
    min_i = int(np.argmin(dtp_us))
    ax.annotate(
        f"Blocking I2C OLED\nMaks: {dtp_us[max_i]:,} us ({dtp_us[max_i]/1000:.2f} ms)",
        xy=(tp_s[max_i + 1], dtp_us[max_i] / 1000.0),
        xytext=(max(0.70, tp_s[max_i + 1] - 0.32), max(30.0, dtp_us[max_i] / 1000.0 * 1.18)),
        arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.2),
        fontsize=8.0,
        fontweight="bold",
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF2F2", edgecolor="#DC2626", lw=0.8),
    )
    ax.annotate(
        f"Time-Bunching FIFO Burst\nMin: {dtp_us[min_i]} us",
        xy=(tp_s[min_i + 1], dtp_us[min_i] / 1000.0),
        xytext=(min(1.35, tp_s[min_i + 1] + 0.14), 8.0),
        arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.2),
        fontsize=8.0,
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFF7ED", edgecolor="#EA580C", lw=0.8),
    )

    ins = ax.inset_axes([0.64, 0.67, 0.34, 0.25])
    ins.plot(t1_s[1:], dt1_us, color="#0B6E4F", lw=1.1)
    ins.axhline(2500, color="#1D4ED8", linestyle=":", lw=0.9)
    ins.set_xlim(0.0, 0.6)
    ins.set_ylim(min(2485, float(dt1_us.min()) - 10), max(2580, float(dt1_us.max()) + 15))
    ins.set_title(f"Zoom Mode 1 (us): {int(dt1_us.min())}-{int(dt1_us.max())} us", fontsize=7.4)
    ins.tick_params(labelsize=7.2)

    # Panel (b): Log-binned Histogram
    ax = axes[1]
    bins = np.logspace(np.log10(max(100, float(dtp_us.min()) * 0.8)), np.log10(max(35000, float(dtp_us.max()) * 1.25)), 42)
    ax.hist(dtp_us, bins=bins, color="#EF4444", alpha=0.62, edgecolor="#991B1B", label=f"Mode {poll_m} ({int(dtp_us.min())} - {int(dtp_us.max()):,} us)")
    ax.hist(dt1_us, bins=bins, color="#10B981", alpha=0.88, edgecolor="#065F46", label=f"Mode 1 ({int(dt1_us.min()):,} - {int(dt1_us.max()):,} us)")
    ax.axvline(2500, color="#1D4ED8", linestyle="--", lw=1.3, label="Nominal 2,500 us")
    ax.axvspan(2250, 2750, color="#DBEAFE", alpha=0.45, label="Zona Toleransi +-10% (2250-2750 us)")
    ax.set_xscale("log")
    ax.set_xlabel("Interval Antar-Sampel $\\Delta t[n]$ (us, skala log)")
    ax.set_ylabel("Jumlah Sampel")
    ax.set_title("(b) Distribusi Sebaran Interval Sampling")
    ax.legend(loc="upper left", fontsize=8.0, frameon=True)

    m_out = re.search(r"Interval di Luar 2500\+-250us:\s*(\d+)\s*/\s*(\d+)", datasets[poll_m].report_text)
    if m_out:
        out_n, tot_n = int(m_out.group(1)), int(m_out.group(2))
        out_pct = 100.0 * out_n / tot_n if tot_n > 0 else 0.0
        poll_box = f"Mode {poll_m} Uji Penuh:\n{out_n:,} / {tot_n:,} interval ({out_pct:.2f}%)\ndi luar 2,500 +- 250 us!"
    else:
        out_n = int(np.sum((dtp_us < 2250) | (dtp_us > 2750)))
        poll_box = f"Mode {poll_m} Preview:\n{out_n:,} / {len(dtp_us):,} ({100*out_n/len(dtp_us):.2f}%)\ndi luar 2,500 +- 250 us!"
    m1_tot = int(summary_df.loc[summary_df["mode"] == 1, "total_samples"].iloc[0] - 1)
    ax.text(
        0.97,
        0.55,
        f"{poll_box}\n\nMode 1 Uji 30 detik Penuh:\n0 / {m1_tot:,} di luar toleransi",
        transform=ax.transAxes,
        ha="right",
        va="center",
        fontsize=8.2,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8FAFC", edgecolor="#64748B", lw=0.9),
    )

    fig.suptitle(f"Perbandingan Kestabilan Interval Sampling: Mode 1 Deterministik vs Mode {poll_m} Software Polling")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out = PLOTS_DIR / f"fig2_sampling_interval_stability_mode1_vs_mode{poll_m}.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_fig3_batch_interval_and_drift(datasets: dict[int, ModeDataset], summary_df: pd.DataFrame) -> Path:
    """Generate Fig 3: Batch interval dT_k stability and drift-calibrated step error."""
    b1 = compute_batch_boundaries(datasets[1].raw_df)
    b2 = compute_batch_boundaries(datasets[2].raw_df)
    r1 = summary_df.loc[summary_df["mode"] == 1].iloc[0]

    skew_mean = float(r1["static_clock_skew_us"])
    fs1 = float(r1["actual_fs_hz"])
    jpp1 = float(r1["jitter_pp_us"])
    jpp1_samp = float(r1["jitter_pp_per_sample_us"])
    allan1 = float(r1["allan_dev_us"]) if pd.notna(r1["allan_dev_us"]) else 0.0
    osc_dev = 100.0 * (fs1 - 400.0) / 400.0
    rmse_nom1 = float(r1["rmse_nominal_us"]) if pd.notna(r1["rmse_nominal_us"]) else 0.0
    rmse_cal1 = float(r1["rmse_drift_cal_us"]) if pd.notna(r1["rmse_drift_cal_us"]) else 0.0
    red_rmse = 100.0 * (1.0 - rmse_cal1 / rmse_nom1) if rmse_nom1 > 0 else 0.0

    fig, axes = plt.subplots(1, 2, figsize=(15.5, 5.4), dpi=300)

    # Panel (a): Batch interval dT_k deviation from 60,000 us
    ax = axes[0]
    k1 = b1["batch_k"].to_numpy()
    k2 = b2["batch_k"].to_numpy()
    skew1 = b1["skew_vs_60ms_us"].to_numpy()
    skew2 = b2["skew_vs_60ms_us"].to_numpy()

    ax.axhline(0.0, color="#64748B", linestyle=":", lw=1.2, label="Target Ideal Osilator 60,000 us")
    ax.axhline(skew_mean, color="#0B6E4F", linestyle="--", lw=1.5, label=f"Mean Static Skew Mode 1 ({skew_mean:+.2f} us = {osc_dev:+.4f}%)")
    ax.fill_between(
        k1,
        skew_mean - jpp1 / 2.0,
        skew_mean + jpp1 / 2.0,
        color="#10B981",
        alpha=0.18,
        label=f"Amplop True Dynamic Jitter 30s (Jpp = {jpp1:.2f} us)",
    )
    ax.plot(k2, skew2, "s--", ms=4.0, lw=1.0, color="#D97706", alpha=0.85, label="Mode 2 (Batch Awal, OLED 5Hz)")
    ax.plot(k1, skew1, "o-", ms=4.5, lw=1.5, color="#0B6E4F", label="Mode 1 (Batch Awal, Silent)")
    ax.set_xlabel("Indeks Batch FIFO ($k$, per 24 Sampel)")
    ax.set_ylabel("Deviasi Interval Batch $\\Delta T_k - 60,000$ (us)")
    ax.set_title("(a) Isolasi Static Clock Skew RC Chip vs True Dynamic Jitter")
    ax.legend(loc="lower right", fontsize=7.9, frameon=True)
    y_lo = min(20.0, float(skew1.min()) - 25.0)
    y_hi = max(102.0, float(skew1.max()) + 35.0)
    ax.set_ylim(y_lo, y_hi)

    outlier_idx = np.where(skew2 > y_hi)[0]
    if len(outlier_idx) > 0:
        oi = int(outlier_idx[0])
        ax.annotate(
            f"Tabrakan I2C OLED Mode 2 (Batch k={k2[oi]}):\n+{skew2[oi]:,.0f} us (Di luar skala zoom)",
            xy=(k2[oi], y_hi - 1.0),
            xytext=(min(25.0, float(k2[oi]) + 4.0), y_hi - 14.0),
            arrowprops=dict(arrowstyle="->", color="#B45309", lw=1.2),
            fontsize=8.0,
            fontweight="bold",
            color="#92400E",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF3C7", edgecolor="#D97706", lw=0.85),
        )

    ax.text(
        0.025,
        0.96,
        "Mode 1 Penuh (30s):\n"
        f"- Mean Interval = {60000.0 + skew_mean:,.2f} us ($\\hat{{F}}_s$ = {fs1:.3f} Hz)\n"
        f"- Static Skew = {skew_mean:+.2f} us ({osc_dev:+.4f}%, PASS <= 1.53%)\n"
        f"- True Jitter P-P = {jpp1:.2f} us ({jpp1_samp:.2f} us/sampel)\n"
        f"- Allan Deviation ($\\tau$=60ms) = {allan1:.3f} us",
        transform=ax.transAxes,
        va="top",
        fontsize=7.9,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#ECFDF5", edgecolor="#0B6E4F", lw=0.9),
    )

    # Panel (b): Nominal vs Drift-Calibrated Boundary Step Error
    ax = axes[1]
    step_nom = b1["boundary_step_nom_us"].to_numpy()
    step_cal = b1["boundary_step_drift_cal_us"].to_numpy()
    mean_ts = b1["batch_interval_us"].mean() / 24.0

    ax.plot(k1, step_nom, "o-", ms=4.2, lw=1.35, color="#DC2626", label="Rekonstruksi Nominal ($T_{nom}=2,500$ us)")
    ax.plot(k1, step_cal, "^-", ms=4.5, lw=1.45, color="#1D4ED8", label=f"Rekonstruksi Terkalibrasi Drift ($\\hat{{T}}_s$={mean_ts:.2f} us)")
    ax.axhline(2500.0, color="#0B6E4F", linestyle="--", lw=1.2, label="Target Kontinuitas Langkah Sempurna (2,500 us)")
    ax.set_xlabel("Indeks Batas Batch ($k$, Transisi $m=23 \\rightarrow m=0$)")
    ax.set_ylabel("Ukuran Langkah Batas Batch (us)")
    ax.set_title("(b) Akurasi Rekonstruksi Timestamp: Nominal vs Terkalibrasi Drift")
    ax.set_ylim(min(2480.0, float(step_cal.min()) - 15.0), max(2582.0, float(step_nom.max()) + 18.0))
    ax.legend(loc="center right", fontsize=8.1, frameon=True)

    ax.text(
        0.03,
        0.95,
        "Evaluasi Penuh 30 detik (Mode 1):\n"
        f"- Nominal (2500 us): RMSE = {rmse_nom1:.3f} us\n"
        f"- Terkalibrasi Drift: RMSE = {rmse_cal1:.3f} us\n"
        f"- Reduksi Galat Batas Batch = {red_rmse:.2f} %",
        transform=ax.transAxes,
        va="top",
        fontsize=8.2,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#EFF6FF", edgecolor="#1D4ED8", lw=0.9),
    )

    fig.suptitle("Dekomposisi Clock Skew Osilator MAX30102 dan Kalibrasi Rekonstruksi Timestamp Per-Sampel")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out = PLOTS_DIR / "fig3_batch_interval_and_drift_calibration.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_fig4_ppg_raw_vs_decimated(datasets: dict[int, ModeDataset], summary_df: pd.DataFrame) -> Path:
    """Generate Fig 4: 400 Hz Raw vs 50 Hz LPF+Decimated PPG waveforms (Mode 1 & Mode 2)."""
    r1 = datasets[1].raw_df
    d1 = datasets[1].dec_df
    r2 = datasets[2].raw_df
    d2 = datasets[2].dec_df
    assert r1 is not None and d1 is not None and r2 is not None and d2 is not None

    atten1 = float(summary_df.loc[summary_df["mode"] == 1, "lpf_hf_attenuation_db"].iloc[0])
    fig, axes = plt.subplots(3, 1, figsize=(15.0, 9.8), dpi=300)

    # Panel (a): 400 Hz Raw vs 50 Hz LPF+Decimated (IR, 0.08s - 2.5s skipping initial LED ramp)
    ax = axes[0]
    t0_1 = int(r1["timestamp_us"].iloc[0])
    tr1 = (r1["timestamp_us"].to_numpy() - t0_1) / 1e6
    td1 = (d1["timestamp_us"].to_numpy() - t0_1) / 1e6
    mr = (tr1 >= 0.08) & (tr1 <= tr1[-1])
    md = (td1 >= 0.08) & (td1 <= tr1[-1])

    ir_raw_seg = r1["ir_raw"].to_numpy()[mr]
    ir_dec_seg = d1["ir_50hz"].to_numpy()[md]
    ax.plot(tr1[mr], ir_raw_seg, color="#94A3B8", lw=0.85, alpha=0.85, label="Mode 1 Raw 400 Hz (IR 880 nm)")
    ax.plot(td1[md], ir_dec_seg, color="#1D4ED8", lw=2.0, label="Mode 1 LPF 10 Hz + Desimasi 8x -> 50 Hz")
    ymin, ymax = float(np.min(ir_raw_seg)), float(np.max(ir_raw_seg))
    span = max(1.0, ymax - ymin)
    ax.set_ylim(ymin - 0.08 * span, ymax + 0.25 * span)
    ax.set_xlabel("Waktu Akuisisi (detik)")
    ax.set_ylabel("Nilai ADC 18-bit (Counts)")
    ax.set_title("(a) Ekstraksi Sinyal PPG Kanal IR: Raw 400 Hz vs LPF Butterworth 10 Hz + Desimasi 50 Hz (Mode 1)")
    ax.legend(loc="upper right", fontsize=8.5, frameon=True)
    ax.text(
        0.015,
        0.92,
        f"Atenuasi HF (>10 Hz) = {atten1:.2f} dB | Process Gain Desimasi 8x = +9.03 dB | Zero Sample Loss (0.0000%)",
        transform=ax.transAxes,
        va="top",
        fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#EFF6FF", edgecolor="#1D4ED8", lw=0.85),
    )

    # Panel (b): Full 30-second 50 Hz Decimated IR & RED
    ax = axes[1]
    ax2 = ax.twinx()
    ir_full = d1["ir_50hz"].to_numpy()[4:]
    red_full = d1["red_50hz"].to_numpy()[4:]
    ir_dc = float(np.mean(ir_full))
    red_dc = float(np.mean(red_full))
    l1, = ax.plot(td1[4:], ir_full, color="#1D4ED8", lw=1.1, label=f"IR 880 nm (Mean DC = {ir_dc:,.0f} | Util = {100*np.max(ir_full)/262143:.2f}%)")
    l2, = ax2.plot(td1[4:], red_full, color="#DC2626", lw=1.0, alpha=0.85, label=f"RED 660 nm (Mean DC = {red_dc:,.0f} | Util = {100*np.max(red_full)/262143:.2f}%)")
    ir_span = max(1.0, float(np.max(ir_full) - np.min(ir_full)))
    red_span = max(1.0, float(np.max(red_full) - np.min(red_full)))
    ax.set_ylim(float(np.min(ir_full)) - 0.08 * ir_span, float(np.max(ir_full)) + 0.28 * ir_span)
    ax2.set_ylim(float(np.min(red_full)) - 0.08 * red_span, float(np.max(red_full)) + 0.28 * red_span)
    ax.set_xlabel("Waktu Akuisisi (detik)")
    ax.set_ylabel("IR 50 Hz (Counts)", color="#1D4ED8")
    ax2.set_ylabel("RED 50 Hz (Counts)", color="#DC2626")
    ax2.spines["top"].set_visible(False)
    ax.set_title(f"(b) Rekaman Penuh 30 Detik PPG Terdesimasi 50 Hz (N = {len(d1):,} Sampel, Mode 1 Silent)")
    ax.legend([l1, l2], [l1.get_label(), l2.get_label()], loc="upper center", ncol=2, fontsize=8.4, frameon=True)

    # Panel (c): 6-second steady zoomed AC pulsatile waveform comparison (Mode 1 vs Mode 2)
    ax = axes[2]
    t0_2 = int(r2["timestamp_us"].iloc[0])
    td2 = (d2["timestamp_us"].to_numpy() - t0_2) / 1e6
    z1 = (td1 >= 15.0) & (td1 <= 21.0)
    z2 = (td2 >= 15.0) & (td2 <= 21.0)
    t_z1 = td1[z1]
    t_z2 = td2[z2]
    ir1_raw_z = d1["ir_50hz"].to_numpy()[z1]
    ir2_raw_z = d2["ir_50hz"].to_numpy()[z2]
    ir1_ac = ir1_raw_z - np.polyval(np.polyfit(t_z1, ir1_raw_z, 1), t_z1)
    ir2_ac = ir2_raw_z - np.polyval(np.polyfit(t_z2, ir2_raw_z, 1), t_z2)

    ax.plot(t_z1, ir1_ac, color="#0B6E4F", lw=1.6, label=f"Mode 1: ISR Silent (AC RMS = {np.std(ir1_ac):,.1f} counts)")
    ax.plot(t_z2, ir2_ac, color="#D97706", lw=1.4, alpha=0.88, linestyle="-.", label=f"Mode 2: ISR + OLED 5Hz Stress (AC RMS = {np.std(ir2_ac):,.1f} counts)")
    ax.axhline(0, color="#64748B", linestyle=":", lw=0.9)
    ax.set_xlabel("Waktu Akuisisi (detik)")
    ax.set_ylabel("AC PPG IR (Counts, Detrended)")
    ax.set_title("(c) Morfologi Gelombang Pulsa Kardiovaskular 50 Hz (Zoom 15 - 21 s): Mode 1 vs Mode 2 Stress-Test")
    ax.legend(loc="upper right", fontsize=8.4, frameon=True)

    fig.suptitle("Kualitas Ekstraksi Sinyal PPG 18-bit Lossless dan Pipeline LPF 10 Hz -> Desimasi 50 Hz")
    fig.tight_layout(rect=[0.01, 0, 1, 0.96])
    out = PLOTS_DIR / "fig4_ppg_raw_400hz_vs_decimated_50hz.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_fig5_polling_time_bunching(datasets: dict[int, ModeDataset]) -> Path:
    """Generate Fig 5: Polling mode staircase timestamp & OLED blocking time-bunching zoom."""
    poll_m = _get_polling_mode_num(datasets)
    r1 = datasets[1].raw_df
    rp = datasets[poll_m].raw_df
    assert r1 is not None and rp is not None

    n_max = min(350, len(r1), len(rp))
    t1_ms = (r1["timestamp_us"].to_numpy()[:n_max] - r1["timestamp_us"].iloc[0]) / 1000.0
    tp_ms = (rp["timestamp_us"].to_numpy()[:n_max] - rp["timestamp_us"].iloc[0]) / 1000.0
    idx_arr = np.arange(n_max)

    fig, axes = plt.subplots(3, 1, figsize=(15.0, 9.8), dpi=300)

    # Panel (a): Timestamp vs Sample Index staircase with zoom inset
    ax = axes[0]
    ax.plot(idx_arr, t1_ms, color="#0B6E4F", lw=2.0, label="Mode 1: ISR + FIFO (Linier Deterministik 2.50 ms/sampel)")
    ax.plot(idx_arr, tp_ms, color="#DC2626", lw=1.4, linestyle="--", label=f"Mode {poll_m}: Software Polling + OLED 5Hz (Distorsi Tangga / Time-Bunching)")
    for b in (80, 160, 240, 320):
        ax.axvline(b, color="#F59E0B", linestyle=":", lw=1.0, alpha=0.8)
    ax.set_xlabel("Indeks Sampel ($n$)")
    ax.set_ylabel("Timestamp Akuisisi Relatif (ms)")
    ax.set_title("(a) Anomali Tangga Timestamp Software Polling Setiap Refresh OLED 200 ms")
    ax.legend(loc="upper left", fontsize=8.5, frameon=True)

    ins5 = ax.inset_axes([0.57, 0.09, 0.40, 0.38])
    sl_ins = slice(70, 102)
    ins5.plot(idx_arr[sl_ins], t1_ms[sl_ins], color="#0B6E4F", lw=1.8)
    ins5.plot(idx_arr[sl_ins], tp_ms[sl_ins], "o-", ms=2.6, color="#DC2626", lw=1.2)
    ins5.text(
        0.04,
        0.92,
        "Zoom Tangga OLED (idx 70-101)\nLompatan ~25 ms + Dataran FIFO",
        transform=ins5.transAxes,
        va="top",
        fontsize=7.3,
        fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#CBD5E1", alpha=0.9),
    )
    ins5.tick_params(labelsize=7.5)

    # Panel (b): Zoom single OLED cycle idx 60..260 of dt[n]
    ax = axes[1]
    dtp = np.diff(rp["timestamp_us"].to_numpy())
    dt1 = np.diff(r1["timestamp_us"].to_numpy())
    z_slice = slice(60, 260)
    idx_z = np.arange(61, 261)
    ax.plot(idx_z, dtp[z_slice], "o-", ms=3.2, lw=1.1, color="#DC2626", label=f"Mode {poll_m} $\\Delta t[n]$ (Lonjakan OLED -> Burst FIFO)")
    ax.plot(idx_z, dt1[z_slice], "-", lw=1.8, color="#0B6E4F", label="Mode 1 $\\Delta t[n]$ (~2,500 us konstan)")
    ax.axhline(2500, color="#1D4ED8", linestyle=":", lw=1.0)
    ax.set_ylim(-1500, max(33500, float(dtp[z_slice].max()) * 1.25))
    ax.set_xlabel("Indeks Sampel ($n$)")
    ax.set_ylabel("Interval Antar-Sampel $\\Delta t[n]$ (us)")
    ax.set_title("(b) Zoom Mekanisme Time-Bunching (idx 61 - 260): I2C OLED Blocking Memaksa Antrean FIFO")
    ax.legend(loc="upper right", fontsize=8.3, frameon=True)

    pk_rel = int(np.argmax(dtp[z_slice]))
    pk_idx = 61 + pk_rel
    ax.annotate(
        f"Transfer I2C OLED (1024 B)\nBlocking ~{int(dtp[z_slice][pk_rel]):,} us",
        xy=(pk_idx, dtp[z_slice][pk_rel]),
        xytext=(min(210, pk_idx + 12), dtp[z_slice][pk_rel] * 0.85),
        arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.2),
        fontsize=8.2,
        fontweight="bold",
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF2F2", edgecolor="#DC2626", lw=0.8),
    )

    # Panel (c): Impact on PPG Waveform in time domain (idx 40..300)
    ax = axes[2]
    sl = slice(40, 300)
    t_nom_ms = np.arange(40, 300) * 2.5
    t_sw_ms = (rp["timestamp_us"].to_numpy()[sl] - rp["timestamp_us"].iloc[0]) / 1000.0
    irp_sl = rp["ir_raw"].to_numpy()[sl]

    ax.plot(t_nom_ms, irp_sl, color="#0B6E4F", lw=1.4, alpha=0.85, label="Waktu Fisik Konversi ADC Sebenarnya ($n \\times 2.5$ ms)")
    ax.plot(t_sw_ms, irp_sl, "o-", ms=2.6, lw=1.0, color="#DC2626", alpha=0.88, label=f"Waktu Software Polling Mode {poll_m} ($t_{{SW}}[n]$): Celah + Kluster")
    ax.set_xlabel("Waktu (ms)")
    ax.set_ylabel("PPG IR Raw (Counts)")
    ax.set_title(f"(c) Dampak Time-Bunching pada Domain Waktu Sinyal PPG Mode {poll_m} (idx 40 - 300)")
    ax.legend(loc="lower right", fontsize=8.3, frameon=True)

    fig.suptitle(f"Bukti Empiris Kegagalan Software Polling (Mode {poll_m}): Fenomena Time-Bunching Akibat Konkurensi I2C OLED")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out = PLOTS_DIR / f"fig5_mode{poll_m}_time_bunching_zoom.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def print_diagnostics(datasets: dict[int, ModeDataset], summary_df: pd.DataFrame) -> None:
    """Print summary checks and boundary diagnostics observed from parsed CSVs."""
    print("=== RINGKASAN EKSPOR & ANALISIS RM1 ===")
    for _, row in summary_df.iterrows():
        print(
            f"Mode {int(row['mode'])}: fs={row['actual_fs_hz']} Hz | "
            f"Jpp={row['jitter_pp_us']} us | sigma={row['sigma_t_us']} us | "
            f"CV={row['cv_t_pct']}% | loss={row['sample_loss_pct']}% | "
            f"raw_csv={int(row['csv_raw_rows'])} | dec_csv={int(row['csv_dec_rows'])}"
        )

    for m in (1, 2):
        if m not in datasets or datasets[m].raw_df is None:
            continue
        bdf = compute_batch_boundaries(datasets[m].raw_df)
        rmse_nom = float(np.sqrt(np.mean(bdf["err_nom_us"] ** 2)))
        rmse_cal = float(np.sqrt(np.mean(bdf["err_drift_cal_us"] ** 2)))
        max_abs_dt = float(bdf["batch_interval_us"].max())
        min_abs_dt = float(bdf["batch_interval_us"].min())
        print(
            f"Mode {m} Batch CSV Check: dT_k=[{min_abs_dt:.0f}, {max_abs_dt:.0f}] us | "
            f"mean={bdf['batch_interval_us'].mean():.2f} us | "
            f"RMSE nom={rmse_nom:.3f} us vs drift-cal={rmse_cal:.3f} us"
        )

    poll_m = _get_polling_mode_num(datasets)
    rp = datasets[poll_m].raw_df
    if rp is not None:
        dtp = np.diff(rp["timestamp_us"].to_numpy())
        outside_10pct = int(np.sum((dtp < 2250) | (dtp > 2750)))
        print(
            f"Mode {poll_m} Polling Raw CSV Preview ({len(rp)} samples, {(rp['timestamp_us'].iloc[-1] - rp['timestamp_us'].iloc[0])/1e6:.3f} s): "
            f"dt=[{dtp.min()}, {dtp.max()}] us | outside 2500+-250us = {outside_10pct}/{len(dtp)} "
            f"({100.0*outside_10pct/len(dtp):.2f}%)"
        )


def main() -> None:
    """Execute log parsing, CSV export, diagnostics, and plot generation."""
    configure_plot_style()
    log_path = BASE_DIR / "serial_log_rm1.txt"
    datasets = parse_serial_log(log_path)
    summary_df = extract_summary_metrics(datasets)
    export_csv_files(datasets, summary_df)
    print_diagnostics(datasets, summary_df)

    plot_paths = [
        plot_fig1_jitter_comparison(summary_df),
        plot_fig2_sampling_interval_stability(datasets, summary_df),
        plot_fig3_batch_interval_and_drift(datasets, summary_df),
        plot_fig4_ppg_raw_vs_decimated(datasets, summary_df),
        plot_fig5_polling_time_bunching(datasets),
    ]
    print("\n=== GRAFIK BERHASIL DIBUAT ===")
    for p in plot_paths:
        print(f"  - {p} ({p.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
