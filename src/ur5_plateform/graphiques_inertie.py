"""
graphiques_inertie.py : graphiques de l'analyse d'inertie.

Utilise matplotlib.figure.Figure (sans pyplot) : sûr dans un QThread, aucune
fenêtre ne s'ouvre. Les figures sont enregistrées en PNG dans `sortie`.

Figures produites :
  - inertie_mesure_vs_modele  : couples mesurés vs modèle (repère base), avec R² et RMSE
  - inertie_matrice           : matrice d'inertie, moments principaux et qualité de l'ajustement
  - inertie_cinematique       : vitesses et accélérations angulaires (3 axes x 2 colonnes)
  - inertie_vitesses_lineaires: vitesses linéaires du TCP (si disponibles)
  - inertie_brut_vs_filtre    : couples loadcell bruts vs filtrés
"""

from matplotlib.figure import Figure
from pathlib import Path
import numpy as np
import pandas as pd

AXES_COULEURS = ["C0", "C1", "C2"]  # x, y, z : même couleur d'une figure à l'autre


def _enregistrer(fig: Figure, sortie: str | Path, prefixe: str, nom: str) -> None:
    fig.savefig(Path(sortie) / f"{prefixe}_{nom}.png", dpi=150)


def tracer_graphiques_inertie(
    *,
    temps_loadcell: np.ndarray,
    temps_robot: np.ndarray,
    df: pd.DataFrame,
    df_robot: pd.DataFrame,
    T_mesure_base: np.ndarray,
    T_modele_base: np.ndarray,
    I_mat: np.ndarray,
    moments: np.ndarray,
    axes_principaux: np.ndarray,
    r2: np.ndarray,
    rmse: np.ndarray,
    sortie: str | Path,
    prefixe: str,
    fs_robot: float,
    cutoff_hz: float,
    savgol_window: int,
    rang: int | None = None,
    cond: float | None = None,
) -> None:
    """
    temps_loadcell, temps_robot : vecteurs de temps (s)
    df                          : DataFrame loadcell (colonnes Tx.. filtrées et Tx_raw..)
    df_robot                    : DataFrame robot (Vx.., Vrx.., Arx..)
    T_mesure_base               : couples mesurés (N·m), repère base, signe déjà corrigé, (N, 3)
    T_modele_base               : couples du modèle (N·m), repère base, (N, 3)
    I_mat, moments, axes_principaux : résultat de l'identification (repère TCP, au CdM)
    r2, rmse                    : qualité de l'ajustement par axe [x, y, z]
    """

    # ---------- 1. Couples mesurés vs modèle (figure principale) ----------
    fig = Figure(figsize=(12, 9))
    axes = fig.subplots(3, 1, sharex=True)
    for i, nom in enumerate(["Mx", "My", "Mz"]):
        axes[i].plot(
            temps_robot, T_mesure_base[:, i], color=AXES_COULEURS[i],
            label="Measured (filtered)",
        )  # fmt: skip
        axes[i].plot(temps_robot, T_modele_base[:, i], "k--", lw=1.2, label="Model")
        axes[i].text(
            0.02, 0.95, f"R² = {r2[i]:.3f}   RMSE = {rmse[i]:.4f} N·m",
            transform=axes[i].transAxes, va="top", fontsize=9,
            bbox={"boxstyle": "round", "fc": "white", "ec": "0.7", "alpha": 0.9},
        )  # fmt: skip
        axes[i].set_ylabel(f"{nom} (N·m)")
        axes[i].legend(loc="upper right", fontsize=8)
        axes[i].grid(True)
    axes[-1].set_xlabel("Elapsed time (s)")
    fig.suptitle("Inertia identification — measured vs model torques (base frame)")
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "inertie_mesure_vs_modele")

    # ---------- 2. Matrice d'inertie et moments principaux ----------
    fig = Figure(figsize=(9, 5))
    ax = fig.subplots()
    ax.axis("off")

    etiquettes = ["x", "y", "z"]
    tab = ax.table(
        cellText=[[f"{I_mat[i, j]:.6f}" for j in range(3)] for i in range(3)],
        rowLabels=etiquettes,
        colLabels=etiquettes,
        loc="upper center",
        cellLoc="center",
    )
    tab.auto_set_font_size(False)
    tab.set_fontsize(10)
    tab.scale(1.0, 1.6)

    lignes = [
        "Principal moments (kg·m²) : " + "   ".join(f"{m:.6f}" for m in moments),
        "R² [Mx My Mz] : " + "   ".join(f"{v:.3f}" for v in r2),
    ]
    if rang is not None and cond is not None:
        lignes.append(f"Regression rank : {rang}/6   |   conditioning : {cond:.1f}")
    if np.any(np.asarray(moments) <= 0):
        lignes.append("WARNING: matrix not positive definite — check sign / delay.")
    ax.text(
        0.5, 0.60, "\n".join(lignes), transform=ax.transAxes,
        ha="center", va="top", fontsize=10,
    )  # fmt: skip
    ax.set_title("Inertia matrix at the centre of mass (TCP frame, kg·m²)", pad=10)
    _enregistrer(fig, sortie, prefixe, "inertie_matrice")

    # ---------- 3. Cinématique : ω (gauche) et α (droite) ----------
    colonnes_omega = ["Vrx", "Vry", "Vrz"]
    colonnes_alpha = ["Arx", "Ary", "Arz"]
    fig = Figure(figsize=(13, 8))
    axes = fig.subplots(3, 2, sharex=True)
    for i in range(3):
        axes[i, 0].plot(
            temps_robot, df_robot[colonnes_omega[i]], color=AXES_COULEURS[i]
        )
        axes[i, 0].set_ylabel(f"{colonnes_omega[i]} (rad/s)")
        axes[i, 1].plot(
            temps_robot, df_robot[colonnes_alpha[i]], color=AXES_COULEURS[i]
        )
        axes[i, 1].set_ylabel(f"{colonnes_alpha[i]} (rad/s²)")
        for j in range(2):
            axes[i, j].axhline(0, color="0.6", lw=0.8, zorder=0)
            axes[i, j].grid(True)
    axes[0, 0].set_title(f"Angular velocity — {fs_robot:.0f} Hz")
    axes[0, 1].set_title(
        f"Angular acceleration — Savitzky-Golay, {savgol_window} samples"
    )
    axes[-1, 0].set_xlabel("Elapsed time (s)")
    axes[-1, 1].set_xlabel("Elapsed time (s)")
    fig.suptitle("TCP angular kinematics")
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "inertie_cinematique")

    # ---------- 4. Vitesses linéaires du TCP ----------
    colonnes_lin = ["Vx", "Vy", "Vz"]
    if all(c in df_robot.columns for c in colonnes_lin):
        fig = Figure(figsize=(12, 8))
        axes = fig.subplots(3, 1, sharex=True)
        for i, axe in enumerate(colonnes_lin):
            axes[i].plot(temps_robot, df_robot[axe], color=AXES_COULEURS[i])
            axes[i].axhline(0, color="0.6", lw=0.8, zorder=0)
            axes[i].set_ylabel(f"{axe} (m/s)")
            axes[i].grid(True)
        axes[-1].set_xlabel("Elapsed time (s)")
        fig.suptitle(f"TCP linear velocities — {fs_robot:.0f} Hz")
        fig.tight_layout()
        _enregistrer(fig, sortie, prefixe, "inertie_vitesses_lineaires")

    # ---------- 5. Couples loadcell : bruts vs filtrés ----------
    fig = Figure(figsize=(12, 9))
    axes = fig.subplots(3, 1, sharex=True)
    for i, axe in enumerate(["Mx", "My", "Mz"]):
        axes[i].plot(temps_loadcell, df[axe + "_raw"], alpha=0.5, label="Raw")
        axes[i].plot(
            temps_loadcell, df[axe], color=AXES_COULEURS[i],
            label=f"Filtered at {cutoff_hz} Hz",
        )  # fmt: skip
        axes[i].set_ylabel(f"{axe} (N·m)")
        axes[i].legend(loc="upper right", fontsize=8)
        axes[i].grid(True)
    axes[-1].set_xlabel("Elapsed time (s)")
    fig.suptitle("Load cell torques: raw vs filtered")
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "inertie_brut_vs_filtre")
