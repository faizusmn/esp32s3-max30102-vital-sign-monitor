"""Analisis komprehensif & visualisasi RM3 untuk Bab 6 Pengujian Skripsi.

Menghitung metrik lengkap sesuai Bab 3.2.5 dan Kisi-kisi Skripsi (hlm. 32-34):
  - N, Mean +/- SD (Sistem vs Referensi)
  - MAE, RMSE (A_rms), MAPE (%), Akurasi (100 - MAPE %)
  - Bias (Mean Signed Error), SD of Error, 95% Bland-Altman LoA
  - Koefisien Korelasi Pearson (r)

Sumber data:
  - Protokol (a) HR, SpO2, RR (5 subjek x 3 kondisi): combined-testing/rm4_results/trial_summary.csv
  - Protokol (b) BP SBP & DBP (5 subjek x 3 Normal):  testing_11-10/rm4_results/trial_summary.csv
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
PROTO_A_CSV = BASE_DIR / "combined-testing" / "rm4_results" / "trial_summary.csv"
PROTO_B_CSV = BASE_DIR / "testing_11-10" / "rm4_results" / "trial_summary.csv"
OUT_DIR = BASE_DIR / "bab6_rm3_results"
PLOTS_DIR = OUT_DIR / "plots"

MPL_CACHE_DIR = Path(tempfile.gettempdir()) / "mpl_rm3_cache"
MPL_CACHE_DIR.mkdir(parents=True, exist_ok=True)
os.environ.setdefault("MPLCONFIGDIR", str(MPL_CACHE_DIR))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def compute_param_metrics(
    df: pd.DataFrame,
    sys_col: str,
    ref_col: str,
    name: str,
    short: str,
    unit: str,
    protocol: str,
) -> dict[str, object]:
    """Compute complete clinical & statistical agreement metrics for one vital sign."""
    valid = df[[sys_col, ref_col]].dropna().astype(float)
    y_sys = valid[sys_col].to_numpy()
    y_ref = valid[ref_col].to_numpy()
    n = len(valid)
    err = y_sys - y_ref
    abs_err = np.abs(err)
    pct_err = 100.0 * abs_err / np.where(np.abs(y_ref) > 1e-9, np.abs(y_ref), np.nan)

    mae = float(np.mean(abs_err))
    rmse = float(np.sqrt(np.mean(err ** 2)))
    mape = float(np.nanmean(pct_err))
    accuracy = 100.0 - mape
    bias = float(np.mean(err))
    sd_err = float(np.std(err, ddof=1)) if n > 1 else 0.0
    loa_lo = bias - 1.96 * sd_err
    loa_hi = bias + 1.96 * sd_err
    r_val = float(np.corrcoef(y_ref, y_sys)[0, 1]) if n > 1 and np.std(y_ref) > 0 and np.std(y_sys) > 0 else float("nan")

    return {
        "protocol": protocol,
        "parameter": name,
        "short_name": short,
        "unit": unit,
        "N": n,
        "sys_mean": round(float(np.mean(y_sys)), 2),
        "sys_sd": round(float(np.std(y_sys, ddof=1)), 2),
        "ref_mean": round(float(np.mean(y_ref)), 2),
        "ref_sd": round(float(np.std(y_ref, ddof=1)), 2),
        "MAE": round(mae, 2),
        "RMSE": round(rmse, 2),
        "MAPE_pct": round(mape, 2),
        "Accuracy_pct": round(accuracy, 2),
        "Bias": round(bias, 2),
        "SD_error": round(sd_err, 2),
        "LoA_95_lower": round(loa_lo, 2),
        "LoA_95_upper": round(loa_hi, 2),
        "min_abs_error": round(float(np.min(abs_err)), 2),
        "max_abs_error": round(float(np.max(abs_err)), 2),
        "pearson_r": round(r_val, 3) if np.isfinite(r_val) else np.nan,
    }


def configure_style() -> None:
    plt.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
            "font.size": 10,
            "axes.titlesize": 11,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.8,
            "axes.labelweight": "bold",
            "axes.grid": True,
            "grid.alpha": 0.28,
            "grid.linestyle": "--",
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    )


def plot_scatter_and_bland_altman(
    df_a: pd.DataFrame,
    df_b: pd.DataFrame,
    summary_df: pd.DataFrame,
) -> list[Path]:
    """Generate publication-grade scatter & Bland-Altman plots for Protocol (a) and (b)."""
    paths: list[Path] = []

    # Figure 1: Protocol (a) HR, SpO2, RR (3x2 grid: Scatter top, Bland-Altman bottom)
    specs_a = [
        ("system_hr_bpm", "ref_hr_bpm", "HR", "BPM", "#1D4ED8"),
        ("system_spo2_pct", "ref_spo2_pct", "SpO2", "%", "#0B6E4F"),
        ("system_rr_bpm", "ref_rr_bpm", "RR", "BrPM", "#7C3AED"),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(16.0, 9.2), dpi=300)
    for col_i, (sc, rc, short, unit, color) in enumerate(specs_a):
        v = df_a[[sc, rc]].dropna().astype(float)
        ys, yr = v[sc].to_numpy(), v[rc].to_numpy()
        row_m = summary_df.loc[summary_df["short_name"] == short].iloc[0]

        ax_s = axes[0, col_i]
        lo = min(yr.min(), ys.min()) - 0.08 * max(1.0, max(yr.max(), ys.max()) - min(yr.min(), ys.min()))
        hi = max(yr.max(), ys.max()) + 0.08 * max(1.0, max(yr.max(), ys.max()) - min(yr.min(), ys.min()))
        ax_s.plot([lo, hi], [lo, hi], "--", color="#64748B", lw=1.2, label="Garis Identitas (y = x)")
        ax_s.scatter(yr, ys, color=color, s=55, alpha=0.88, edgecolor="white", linewidth=0.7)
        ax_s.set_xlim(lo, hi)
        ax_s.set_ylim(lo, hi)
        ax_s.set_xlabel(f"Referensi Omicron ({unit})")
        ax_s.set_ylabel(f"Prototipe ({unit})")
        ax_s.set_title(f"Korelasi {short} (N={int(row_m['N'])}, r={row_m['pearson_r']:.3f})")
        ax_s.text(
            0.04,
            0.94,
            f"MAE = {row_m['MAE']:.2f} {unit}\nRMSE = {row_m['RMSE']:.2f} {unit}\nMAPE = {row_m['MAPE_pct']:.2f}% (Akurasi {row_m['Accuracy_pct']:.2f}%)",
            transform=ax_s.transAxes,
            va="top",
            fontsize=8.2,
            bbox=dict(boxstyle="round,pad=0.28", facecolor="#F8FAFC", edgecolor="#64748B", lw=0.8),
        )

        ax_b = axes[1, col_i]
        mean_v = 0.5 * (yr + ys)
        diff_v = ys - yr
        bias, lo_a, hi_a = float(row_m["Bias"]), float(row_m["LoA_95_lower"]), float(row_m["LoA_95_upper"])
        ax_b.scatter(mean_v, diff_v, color=color, s=55, alpha=0.88, edgecolor="white", linewidth=0.7)
        ax_b.axhline(0.0, color="#94A3B8", linestyle=":", lw=1.0)
        ax_b.axhline(bias, color="#0B6E4F", linestyle="-", lw=1.4, label=f"Bias = {bias:+.2f}")
        ax_b.axhline(hi_a, color="#DC2626", linestyle="--", lw=1.2, label=f"+1.96 SD = {hi_a:+.2f}")
        ax_b.axhline(lo_a, color="#DC2626", linestyle="--", lw=1.2, label=f"-1.96 SD = {lo_a:+.2f}")
        ax_b.set_xlabel(f"Rata-rata Sistem & Referensi ({unit})")
        ax_b.set_ylabel(f"Selisih Sistem - Referensi ({unit})")
        ax_b.set_title(f"Bland-Altman {short} (95% LoA)")
        ax_b.legend(loc="best", fontsize=7.8, frameon=True)

    fig.suptitle("Validasi Parameter Tanda Vital Protokol (a): HR, SpO2, dan RR (5 Subjek x 3 Aktivitas)")
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    p1 = PLOTS_DIR / "fig_rm3_protocol_a_hr_spo2_rr.png"
    fig.savefig(p1, dpi=300)
    plt.close(fig)
    paths.append(p1)

    # Figure 2: Protocol (b) SBP & DBP (2x2 grid)
    specs_b = [
        ("system_sbp", "ref_sbp", "SBP", "mmHg", "#D97706"),
        ("system_dbp", "ref_dbp", "DBP", "mmHg", "#0284C7"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 9.0), dpi=300)
    for col_i, (sc, rc, short, unit, color) in enumerate(specs_b):
        v = df_b[[sc, rc]].dropna().astype(float)
        ys, yr = v[sc].to_numpy(), v[rc].to_numpy()
        row_m = summary_df.loc[summary_df["short_name"] == short].iloc[0]

        ax_s = axes[0, col_i]
        lo = min(yr.min(), ys.min()) - 8.0
        hi = max(yr.max(), ys.max()) + 8.0
        ax_s.plot([lo, hi], [lo, hi], "--", color="#64748B", lw=1.2, label="Garis Identitas (y = x)")
        ax_s.scatter(yr, ys, color=color, s=58, alpha=0.88, edgecolor="white", linewidth=0.7)
        ax_s.set_xlim(lo, hi)
        ax_s.set_ylim(lo, hi)
        ax_s.set_xlabel(f"Referensi Omron ({unit})")
        ax_s.set_ylabel(f"Prototipe TinyML CAE ({unit})")
        ax_s.set_title(f"Sebaran {short} (N={int(row_m['N'])}, r={row_m['pearson_r']:.3f})")
        ax_s.text(
            0.04,
            0.94,
            f"MAE = {row_m['MAE']:.2f} {unit}\nRMSE = {row_m['RMSE']:.2f} {unit}\nMAPE = {row_m['MAPE_pct']:.2f}% (Akurasi {row_m['Accuracy_pct']:.2f}%)",
            transform=ax_s.transAxes,
            va="top",
            fontsize=8.3,
            bbox=dict(boxstyle="round,pad=0.28", facecolor="#F8FAFC", edgecolor="#64748B", lw=0.8),
        )

        ax_b = axes[1, col_i]
        mean_v = 0.5 * (yr + ys)
        diff_v = ys - yr
        bias, lo_a, hi_a = float(row_m["Bias"]), float(row_m["LoA_95_lower"]), float(row_m["LoA_95_upper"])
        ax_b.scatter(mean_v, diff_v, color=color, s=58, alpha=0.88, edgecolor="white", linewidth=0.7)
        ax_b.axhline(0.0, color="#94A3B8", linestyle=":", lw=1.0)
        ax_b.axhline(bias, color="#0B6E4F", linestyle="-", lw=1.4, label=f"Bias = {bias:+.2f}")
        ax_b.axhline(hi_a, color="#DC2626", linestyle="--", lw=1.2, label=f"+1.96 SD = {hi_a:+.2f}")
        ax_b.axhline(lo_a, color="#DC2626", linestyle="--", lw=1.2, label=f"-1.96 SD = {lo_a:+.2f}")
        ax_b.set_xlabel(f"Rata-rata Sistem & Referensi ({unit})")
        ax_b.set_ylabel(f"Selisih Sistem - Referensi ({unit})")
        ax_b.set_title(f"Bland-Altman {short} (95% LoA)")
        ax_b.legend(loc="best", fontsize=8.0, frameon=True)

    fig.suptitle(f"Validasi Tekanan Darah Protokol (b): SBP & DBP Kondisi Normal (N={int(summary_df.loc[summary_df['short_name']=='SBP','N'].iloc[0])})")
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    p2 = PLOTS_DIR / "fig_rm3_protocol_b_bp.png"
    fig.savefig(p2, dpi=300)
    plt.close(fig)
    paths.append(p2)

    return paths


def main() -> None:
    configure_style()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)

    df_a = pd.read_csv(PROTO_A_CSV)
    df_b = pd.read_csv(PROTO_B_CSV)
    df_b_normal = df_b[df_b["condition"].astype(str).str.lower() == "normal"].copy()

    rows = [
        compute_param_metrics(df_a, "system_hr_bpm", "ref_hr_bpm", "Heart Rate (HR)", "HR", "BPM", "Protokol (a) 3 Aktivitas"),
        compute_param_metrics(df_a, "system_spo2_pct", "ref_spo2_pct", "Oxygen Saturation (SpO2)", "SpO2", "%", "Protokol (a) 3 Aktivitas"),
        compute_param_metrics(df_a, "system_rr_bpm", "ref_rr_bpm", "Respiratory Rate (RR)", "RR", "BrPM", "Protokol (a) 3 Aktivitas"),
        compute_param_metrics(df_b_normal, "system_sbp", "ref_sbp", "Systolic Blood Pressure (SBP)", "SBP", "mmHg", "Protokol (b) Normal"),
        compute_param_metrics(df_b_normal, "system_dbp", "ref_dbp", "Diastolic Blood Pressure (DBP)", "DBP", "mmHg", "Protokol (b) Normal"),
    ]
    summary_df = pd.DataFrame(rows)
    summary_df.to_csv(OUT_DIR / "rm3_bab6_summary_metrics.csv", index=False)

    print("=== RINGKASAN METRIK RM3 BAB 6 (+MAPE & AKURASI) ===")
    print(summary_df[["short_name", "N", "MAE", "RMSE", "MAPE_pct", "Accuracy_pct", "Bias", "SD_error", "LoA_95_lower", "LoA_95_upper", "pearson_r"]].to_string(index=False))

    # Cek kelengkapan Normal BP per subjek
    bp_counts = df_b_normal.dropna(subset=["system_sbp", "ref_sbp"]).groupby("subject_id").size().to_dict()
    print("\nKelengkapan Normal BP per subjek (testing_11-10):", bp_counts)

    plots = plot_scatter_and_bland_altman(df_a, df_b_normal, summary_df)
    print("\nGrafik RM3 Bab 6 dibuat:")
    for p in plots:
        print(f"  - {p} ({p.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
