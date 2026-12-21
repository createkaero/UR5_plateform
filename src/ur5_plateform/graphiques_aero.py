"""
graphiques_aero.py : graphiques pédagogiques pour les mesures aérodynamiques statiques.

Remplace toute la section « GRAPHIQUES » de analyse_aero (sauf le graphique
loadcell brut vs filtré, qui reste inchangé). Utilise matplotlib.figure.Figure
(sans pyplot) : sûr dans un QThread, aucune fenêtre ne s'ouvre.

Figures produites (PNG, dans `sortie`) :
  - aero_angles                : angles de l'avion sur les paliers
  - aero_longitudinal          : CL(α), CD(α), polaire CL(CD), Cm(α)
  - aero_lateral               : CY(β), Cl(β), Cn(β)
  - aero_phi                   : les 6 coefficients en fonction de φ
  - aero_tableau_regression    : tableau de la régression globale

Le `paliers` attendu contient : alpha_deg, beta_deg, phi_deg (optionnel),
tangage_deg, roulis_deg, lacet_deg, CL, CD, CYw, Cl, Cm, Cn (+ _std pour les
coefficients du repère avion).
"""

from collections.abc import Callable
from collections.abc import Sequence
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from numpy.typing import ArrayLike
from pathlib import Path
import numpy as np
import pandas as pd

COEFFS = ["CX", "CY", "CZ", "Cl", "Cm", "Cn"]

LABELS_ANGLES = {
    "tangage": "pitch",
    "roulis": "roll",
    "lacet": "yaw",
    "alpha": "alpha",
    "beta": "beta",
    "phi": "phi",
}

LABELS_COEFF = {
    "CL": r"$C_L$", "CD": r"$C_D$", "CYw": r"$C_Y$",
    "Cl": r"$C_l$", "Cm": r"$C_m$", "Cn": r"$C_n$",
    "CX": r"$C_X$", "CY": r"$C_Y$", "CZ": r"$C_Z$",
}  # fmt: skip

# Une couleur fixe par coefficient, identique d'une figure à l'autre.
COULEURS = {
    "CL": "C0", "CD": "C3", "CYw": "C4",
    "Cl": "C1", "Cm": "C2", "Cn": "C5",
    "CX": "C6", "CY": "C7", "CZ": "C8",
}  # fmt: skip

LABELS_X = {
    "alpha_deg": "Angle of attack α (°)",
    "beta_deg": "Sideslip β (°)",
    "phi_deg": "Angle φ (°)",
}


# ============================================================
# OUTILS
# ============================================================


def _enregistrer(fig: Figure, sortie: str | Path, prefixe: str, nom: str) -> None:
    fig.savefig(Path(sortie) / f"{prefixe}_{nom}.png", dpi=150)


def _selection(
    paliers: pd.DataFrame, x_col: str, autres: list[str], tol_deg: float
) -> pd.DataFrame:
    """Paliers où les autres angles sont ≈ 0 (|angle| < tol), triés selon x_col."""
    masque = np.ones(len(paliers), dtype=bool)
    for c in autres:
        if c in paliers.columns:
            masque &= np.abs(paliers[c].to_numpy()) < tol_deg
    return paliers.loc[masque].sort_values(x_col)


def _ajuste_droite(x_deg: ArrayLike, y: ArrayLike) -> tuple[float, float, float] | None:
    """Droite y = ordonnée + pente·x (x en rad). Renvoie (pente, ordonnée, sigma_pente)."""
    x = np.radians(np.asarray(x_deg, dtype=float))
    y = np.asarray(y, dtype=float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if len(x) < 2 or np.ptp(x) == 0:
        return None
    sigma = np.nan
    if len(x) >= 4:  # np.polyfit(cov=True) exige plus de 3 points
        (pente, ordonnee), cov = np.polyfit(x, y, 1, cov=True)
        sigma = float(np.sqrt(cov[0, 0]))
    else:
        pente, ordonnee = np.polyfit(x, y, 1)
    return float(pente), float(ordonnee), sigma


def _ajuste_parabole(
    x_deg: ArrayLike, y: ArrayLike
) -> tuple[float, float, float, float] | None:
    """Parabole y = a·x² + b·x + c (x en rad). Renvoie (a, b, c, sigma_a) ou None."""
    x = np.radians(np.asarray(x_deg, dtype=float))
    y = np.asarray(y, dtype=float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if len(x) < 3 or np.ptp(x) == 0:
        return None
    sigma_a = np.nan
    if (
        len(x) >= 5
    ):  # np.polyfit(cov=True) exige plus de 3 points ; marge pour 3 paramètres
        (a, b, c), cov = np.polyfit(x, y, 2, cov=True)
        sigma_a = float(np.sqrt(cov[0, 0]))
    else:
        a, b, c = np.polyfit(x, y, 2)
    return float(a), float(b), float(c), sigma_a


def _interp_cm(pente: float) -> str:
    return "Stable in pitch (Cm_α < 0)" if pente < 0 else "Unstable in pitch (Cm_α > 0)"


def _interp_cn(pente: float) -> str:
    if pente > 0:
        return "Directionally stable (weathercock)"
    return "Directionally unstable"


def _interp_cl(pente: float) -> str:
    if pente < 0:
        return "Stabilizing dihedral effect (Cl_β < 0)"
    return "Destabilizing dihedral effect (Cl_β > 0)"


def _courbe(
    ax: Axes,
    d: pd.DataFrame,
    x_col: str,
    nom: str,
    symbole: str | None = None,
    interpretation: Callable[[float], str] | None = None,
    pente_theorique: float | None = None,
    fit: bool = True,
) -> None:
    """Mesures (avec barres d'erreur si dispo) + droite d'ajustement annotée."""
    x, y = d[x_col].to_numpy(), d[nom].to_numpy()
    couleur = COULEURS.get(nom, "C0")
    std = nom + "_std"

    if std in d.columns:
        ax.errorbar(
            x, y, yerr=d[std].to_numpy(), fmt="o", capsize=3,
            color=couleur, label="Measurements",
        )  # fmt: skip
    else:
        ax.plot(x, y, "o", color=couleur, label="Measurements")

    ax.axhline(0, color="0.6", lw=0.8, zorder=0)

    if fit:
        r = _ajuste_droite(x, y)
        if r is not None:
            pente, ordonnee, sigma = r
            xl = np.linspace(x.min(), x.max(), 100)
            ax.plot(
                xl, ordonnee + pente * np.radians(xl), "--",
                color=couleur, label="Linear fit",
            )  # fmt: skip

            lignes: list[str] = []
            if symbole:
                txt = f"{symbole} = {pente:.2f}"
                if np.isfinite(sigma):
                    txt += f" ± {sigma:.2f}"
                lignes.append(txt + r" rad$^{-1}$")
            if interpretation:
                lignes.append(interpretation(pente))
            if lignes:
                ax.text(
                    0.03, 0.97, "\n".join(lignes), transform=ax.transAxes,
                    va="top", fontsize=9,
                    bbox={"boxstyle": "round", "fc": "white", "ec": "0.7", "alpha": 0.9},
                )  # fmt: skip

            # Pente théorique (ligne portante) passant par le même angle de portance nulle
            if pente_theorique is not None and pente != 0:
                alpha0 = -ordonnee / pente  # rad
                ax.plot(
                    xl, pente_theorique * (np.radians(xl) - alpha0), ":", color="k",
                    label=f"Lifting-line slope ({pente_theorique:.2f} rad⁻¹)",
                )  # fmt: skip

    ax.set_xlabel(LABELS_X.get(x_col, x_col))
    ax.set_ylabel(LABELS_COEFF.get(nom, nom))
    ax.grid(True)
    ax.legend(loc="lower right", fontsize=8)


def _courbe_parabole(ax: Axes, d: pd.DataFrame, x_col: str, nom: str) -> None:
    """Mesures (avec barres d'erreur si dispo) + parabole d'ajustement annotée."""
    x, y = d[x_col].to_numpy(), d[nom].to_numpy()
    couleur = COULEURS.get(nom, "C0")
    std = nom + "_std"

    if std in d.columns:
        ax.errorbar(x, y, yerr=d[std].to_numpy(), fmt="o", capsize=3,
                    color=couleur, label="Measurements")  # fmt: skip
    else:
        ax.plot(x, y, "o", color=couleur, label="Measurements")

    ax.axhline(0, color="0.6", lw=0.8, zorder=0)

    r = _ajuste_parabole(x, y)
    if r is not None:
        a, b, c, sigma_a = r
        xl = np.linspace(x.min(), x.max(), 200)
        xr = np.radians(xl)
        ax.plot(xl, a * xr**2 + b * xr + c, "--", color=couleur,
                label="Parabolic fit")  # fmt: skip

        a_txt = f"a = {a:.2f}"
        if np.isfinite(sigma_a):
            a_txt += f" ± {sigma_a:.2f}"
        lignes = [
            r"$C_D = a\,\alpha^2 + b\,\alpha + c$",
            a_txt + r" rad$^{-2}$",
            f"b = {b:.3f} rad$^{{-1}}$",
            f"c = {c:.4f}",
        ]
        # Minimum de traînée : α_min = -b / (2a), seulement si la parabole est convexe
        if a > 0:
            a_min = np.degrees(-b / (2 * a))
            lignes.append(f"Min. drag at α = {a_min:.1f}°")
        ax.text(0.03, 0.97, "\n".join(lignes), transform=ax.transAxes,
                va="top", fontsize=9,
                bbox={"boxstyle": "round", "fc": "white", "ec": "0.7", "alpha": 0.9})  # fmt: skip

    ax.set_xlabel(LABELS_X.get(x_col, x_col))
    ax.set_ylabel(LABELS_COEFF.get(nom, nom))
    ax.grid(True)
    ax.legend(loc="lower right", fontsize=8)


# ============================================================
# FONCTION PRINCIPALE
# ============================================================


def tracer_graphiques_aero(
    paliers: pd.DataFrame,
    noms: Sequence[str],
    M: pd.DataFrame,
    E: pd.DataFrame,
    r2: Sequence[float] | np.ndarray,
    sortie: str | Path,
    prefixe: str,
    ar: float | None = None,
    e_oswald: float = 0.9,
    tol_deg: float = 1.0,
) -> None:
    """
    paliers  : DataFrame des paliers (voir en-tête du module)
    noms     : régresseurs utilisés (liste, ex. ["1", "alpha", "beta", "phi"])
    M, E     : DataFrames (coefficients, incertitudes) de la régression globale
    r2       : R² par coefficient (même ordre que COEFFS)
    ar       : allongement b²/S ; si fourni, trace la pente théorique de CL(α)
    e_oswald : facteur d'efficacité pour la ligne portante
    tol_deg  : tolérance (°) pour considérer un angle « ≈ 0 » dans les balayages
    """
    # Pente théorique CLα (ligne portante, profil mince a0 = 2π)
    pente_th = None
    if ar:
        pente_th = 2 * np.pi / (1 + 2 / (ar * e_oswald))

    a_phi = "phi_deg" in paliers.columns
    tol_txt = f"{tol_deg:g}"

    # ---------- 1. Angles sur les paliers ----------
    fig = Figure(figsize=(12, 4))
    ax = fig.subplots()
    for nom in ["tangage", "roulis", "lacet", "alpha", "beta", "phi"]:
        col = nom + "_deg"
        if col in paliers.columns:
            ax.plot(paliers[col].to_numpy(), "o-", ms=3, label=LABELS_ANGLES[nom])
    ax.set_xlabel("Step number")
    ax.set_ylabel("Angle (°)")
    ax.set_title("Aircraft angles over the steps (0 = reference pose)")
    ax.legend()
    ax.grid(True)
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "aero_angles")

    # ---------- 2. Figure longitudinale (β ≈ 0, φ ≈ 0) ----------
    d = _selection(paliers, "alpha_deg", ["beta_deg", "phi_deg"], tol_deg)
    if len(d) >= 2:
        fig = Figure(figsize=(12, 9))
        axes = fig.subplots(2, 2)

        _courbe(axes[0, 0], d, "alpha_deg", "CL", symbole=r"$C_{L\alpha}$",
                pente_theorique=pente_th)  # fmt: skip
        axes[0, 0].set_title("Lift")

        _courbe_parabole(axes[0, 1], d, "alpha_deg", "CD")
        axes[0, 1].set_title("Drag")

        # Polaire CL(CD), points annotés par α
        ax = axes[1, 0]
        ax.plot(d["CD"], d["CL"], "o-", color=COULEURS["CL"], label="Measurements")
        if len(d) <= 20:
            for _, r in d.iterrows():
                ax.annotate(
                    f"{r['alpha_deg']:.0f}°", (r["CD"], r["CL"]),
                    textcoords="offset points", xytext=(4, 4), fontsize=7,
                )  # fmt: skip
        ax.axhline(0, color="0.6", lw=0.8, zorder=0)
        ax.set_xlabel(r"$C_D$")
        ax.set_ylabel(r"$C_L$")
        ax.set_title("Polar (labels = α)")
        ax.grid(True)
        ax.legend(loc="lower right", fontsize=8)

        _courbe(axes[1, 1], d, "alpha_deg", "Cm", symbole=r"$C_{m\alpha}$",
                interpretation=_interp_cm)  # fmt: skip
        axes[1, 1].set_title("Pitching moment")

        fig.suptitle(f"Longitudinal aerodynamics (|β| < {tol_txt}°, |φ| < {tol_txt}°)")
        fig.tight_layout()
        _enregistrer(fig, sortie, prefixe, "aero_longitudinal")
    else:
        print(
            f"\nPas assez de paliers avec |beta| et |phi| < {tol_txt}° "
            "pour tracer la figure longitudinale."
        )

    # ---------- 3. Figure latérale-directionnelle (α ≈ 0, φ ≈ 0) ----------
    d = _selection(paliers, "beta_deg", ["alpha_deg", "phi_deg"], tol_deg)
    if len(d) >= 2:
        fig = Figure(figsize=(15, 4.8))
        axes = fig.subplots(1, 3)

        _courbe(axes[0], d, "beta_deg", "CYw", symbole=r"$C_{Y\beta}$")
        axes[0].set_title("Side force")

        _courbe(axes[1], d, "beta_deg", "Cl", symbole=r"$C_{l\beta}$",
                interpretation=_interp_cl)  # fmt: skip
        axes[1].set_title("Rolling moment")

        _courbe(axes[2], d, "beta_deg", "Cn", symbole=r"$C_{n\beta}$",
                interpretation=_interp_cn)  # fmt: skip
        axes[2].set_title("Yawing moment")

        fig.suptitle(
            f"Lateral-directional aerodynamics (|α| < {tol_txt}°, |φ| < {tol_txt}°)"
        )
        fig.tight_layout()
        _enregistrer(fig, sortie, prefixe, "aero_lateral")
    else:
        print(
            f"\nPas assez de paliers avec |alpha| et |phi| < {tol_txt}° "
            "pour tracer la figure latérale."
        )

    # ---------- 4. Effet de φ (α ≈ 0, β ≈ 0) ----------
    if a_phi:
        d = _selection(paliers, "phi_deg", ["alpha_deg", "beta_deg"], tol_deg)
        if len(d) >= 2:
            fig = Figure(figsize=(14, 7))
            axes = fig.subplots(2, 3)
            for ax, nom in zip(axes.ravel(), COEFFS):
                _courbe(
                    ax, d, "phi_deg", nom, symbole=LABELS_COEFF[nom] + r"$_\varphi$"
                )
            fig.suptitle(
                f"Aerodynamic coefficients as a function of φ "
                f"(|α| < {tol_txt}°, |β| < {tol_txt}°)"
            )
            fig.tight_layout()
            _enregistrer(fig, sortie, prefixe, "aero_phi")
        else:
            print(
                f"\nPas assez de paliers avec |alpha| et |beta| < {tol_txt}° "
                "pour tracer les coefficients en fonction de phi."
            )

    # ---------- 5. Tableau de la régression globale ----------
    fig = Figure(figsize=(10, 4.5))
    ax = fig.subplots()
    ax.axis("off")

    tableau: list[list[str]] = []
    for nom in COEFFS:
        ligne = [nom]
        for param in noms:
            ligne.append(f"{M.loc[nom, param]:.4f} ± {E.loc[nom, param]:.4f}")
        ligne.append(f"{r2[COEFFS.index(nom)]:.3f}")
        tableau.append(ligne)

    entetes = (
        ["Coefficient"]
        + ["Intercept" if p == "1" else f"Slope {p} (rad⁻¹)" for p in noms]
        + ["R²"]
    )
    tab = ax.table(cellText=tableau, colLabels=entetes, loc="center", cellLoc="center")
    tab.auto_set_font_size(False)
    tab.set_fontsize(9)
    tab.scale(1.15, 1.6)
    ax.set_title("Linear regression results (± 1 sigma uncertainty)", pad=20)
    _enregistrer(fig, sortie, prefixe, "aero_tableau_regression")
