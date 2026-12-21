"""
analyses.py : traitement d'inertie et de mesures aérodynamiques.

Chaque fonction a la signature (chemin_csv: str, dossier_sortie: str), compatible
avec AnalyseThread. Les graphiques sont créés avec matplotlib.figure.Figure
(sans pyplot) puis enregistrés en PNG : c'est sûr à exécuter hors du thread
principal de Qt, et aucune fenêtre matplotlib ne s'ouvre.
"""

from .graphiques_aero import tracer_graphiques_aero
from .graphiques_inertie import tracer_graphiques_inertie
from matplotlib.figure import Figure
from pathlib import Path
from scipy.signal import butter
from scipy.signal import savgol_filter
from scipy.signal import sosfiltfilt
from scipy.spatial.transform import Rotation
import numpy as np
import pandas as pd

# ============================================================
# OUTILS COMMUNS
# ============================================================

FS_LOADCELL = 1000  # Hz
CUTOFF_HZ = 5  # passe-bas loadcell (Hz)

CHANNELS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
LINEAR_VELOCITIES = ["Vx", "Vy", "Vz"]
ANGULAR_VELOCITIES = ["Vrx", "Vry", "Vrz"]
POSITION_COLUMNS = ["X", "Y", "Z"]
ORIENTATION_COLUMNS = ["Rx", "Ry", "Rz"]
ROBOT_COLUMNS = (
    LINEAR_VELOCITIES + ANGULAR_VELOCITIES + POSITION_COLUMNS + ORIENTATION_COLUMNS
)


def low_pass_filter(
    data: np.ndarray, cutoff: float = CUTOFF_HZ, fs: float = FS_LOADCELL
) -> np.ndarray:
    """Butterworth d'ordre 3, appliqué dans les deux sens (pas de déphasage)."""
    sos = butter(3, cutoff, btype="low", fs=fs, output="sos")
    return sosfiltfilt(sos, data, axis=0)


def _nettoyer_colonnes(colonnes: pd.Index) -> pd.Index:
    return (
        colonnes.str.replace("**", "", regex=False)
        .str.replace("&#x5A;", "Z", regex=False)
        .str.strip()
    )


def _temps_depuis_timestamp(df: pd.DataFrame) -> np.ndarray:
    timestamp = pd.to_numeric(df["timestamp"], errors="raise")
    temps = (timestamp.to_numpy(dtype=np.float64) - float(timestamp.iloc[0])) * 1e-9
    if not np.all(np.isfinite(temps)) or not np.all(np.diff(temps) > 0):
        raise ValueError(
            "Les timestamps doivent être finis, strictement croissants et uniques."
        )
    return temps


def _lignes_robot(df: pd.DataFrame, temps: np.ndarray) -> np.ndarray:
    """Indices des lignes où les données du robot changent (mise à jour robot)."""
    robot_data = df[ROBOT_COLUMNS].to_numpy(dtype=np.float64)
    changement = np.zeros(len(df), dtype=bool)
    changement[0] = True
    changement[1:] = np.any(robot_data[1:] != robot_data[:-1], axis=1)
    return np.flatnonzero(changement)


def _enregistrer(fig: Figure, dossier: Path, prefixe: str, nom: str) -> Path:
    chemin = Path(dossier) / f"{prefixe}_{nom}.png"
    fig.savefig(chemin, dpi=150)
    return chemin


# ============================================================
# 1. ANALYSE D'INERTIE
# ============================================================

# La loadcell mesure la réaction (effort de l'objet sur le capteur), donc
# de signe opposé au couple appliqué à l'objet.
SIGNE_COUPLE = -1.0

WINDOW_SIZE = 50  # affichage uniquement
SAVGOL_WINDOW = 195  # impair ; ~0.25 s
SAVGOL_POLY = 3

_BASES = [
    np.array([[1, 0, 0], [0, 0, 0], [0, 0, 0]], float),  # Ixx
    np.array([[0, 0, 0], [0, 1, 0], [0, 0, 0]], float),  # Iyy
    np.array([[0, 0, 0], [0, 0, 0], [0, 0, 1]], float),  # Izz
    np.array([[0, 1, 0], [1, 0, 0], [0, 0, 0]], float),  # Ixy
    np.array([[0, 0, 1], [0, 0, 0], [1, 0, 0]], float),  # Ixz
    np.array([[0, 0, 0], [0, 0, 1], [0, 1, 0]], float),  # Iyz
]


def _bloc_regresseur(w: np.ndarray, a: np.ndarray) -> np.ndarray:
    return np.column_stack([E @ a + np.cross(w, E @ w) for E in _BASES])


def analyse_inertie(
    chemin_csv: str,
    dossier_sortie: str,
    V_VENT: float,
    RHO: float,
    S_REF: float,
    C_REF: float,
    B_REF: float,
) -> dict[str, np.ndarray]:
    sortie = Path(dossier_sortie)
    prefixe = Path(chemin_csv).stem

    # ---------- Chargement ----------
    df = pd.read_csv(chemin_csv)
    df.columns = _nettoyer_colonnes(df.columns)

    required = ["timestamp"] + CHANNELS + ANGULAR_VELOCITIES
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(f"Colonnes manquantes dans le CSV : {missing}")

    for c in CHANNELS + ROBOT_COLUMNS:
        if c in df.columns:
            df[c] = pd.to_numeric(df[c], errors="coerce")

    temps_complet = _temps_depuis_timestamp(df)
    temps_loadcell = temps_complet

    # ---------- Filtrage loadcell ----------
    valid = df[CHANNELS].notna().all(axis=1).to_numpy()
    if valid.sum() < 10:
        raise ValueError("Pas assez de mesures valides pour filtrer la loadcell.")

    for c in CHANNELS:
        df[c + "_raw"] = df[c].copy()

    filtered = low_pass_filter(df.loc[valid, CHANNELS].to_numpy(dtype=np.float64))
    for i, c in enumerate(CHANNELS):
        df.loc[valid, c] = filtered[:, i]

    temps_total = temps_loadcell[-1] - temps_loadcell[0]
    fs_globale = (len(temps_loadcell) - 1) / temps_total
    print(f"Nombre total de mesures : {len(temps_loadcell)}")
    print(f"Durée totale : {temps_total:.6f} s")
    print(f"Fréquence globale : {fs_globale:.2f} Hz")

    # ---------- Données robot ----------
    indices_robot = _lignes_robot(df, temps_complet)
    temps_robot = temps_complet[indices_robot]
    df_robot = df.iloc[indices_robot].copy().reset_index(drop=True)

    dt_robot = np.diff(temps_robot)
    dt_robot = dt_robot[np.isfinite(dt_robot) & (dt_robot > 0)]
    if len(dt_robot) == 0:
        raise ValueError("Impossible de déterminer la fréquence réelle du robot.")
    fs_robot = 1.0 / np.mean(dt_robot)
    print(f"Fréquence robot estimée : {fs_robot:.2f} Hz")

    # ---------- Accélérations angulaires ----------
    dt = 1.0 / fs_robot
    for axe in ANGULAR_VELOCITIES:
        vitesse = df_robot[axe].to_numpy(dtype=np.float64)
        acceleration = np.full(len(vitesse), np.nan)
        idx = np.flatnonzero(np.isfinite(vitesse))
        if len(idx) >= SAVGOL_WINDOW:
            cuts = np.flatnonzero(np.diff(idx) > 1) + 1
            for seg in np.split(idx, cuts):
                if len(seg) >= SAVGOL_WINDOW:
                    acceleration[seg] = savgol_filter(
                        vitesse[seg],
                        SAVGOL_WINDOW,
                        SAVGOL_POLY,
                        deriv=1,
                        delta=dt,
                        mode="interp",
                    )
        df_robot["A" + axe[1:]] = acceleration

    # ---------- Identification (moindres carrés) ----------
    R_bt = Rotation.from_rotvec(
        df_robot[ORIENTATION_COLUMNS].to_numpy(dtype=np.float64)
    ).as_matrix()

    omega_base = df_robot[ANGULAR_VELOCITIES].to_numpy(dtype=np.float64)
    alpha_base = df_robot[["Arx", "Ary", "Arz"]].to_numpy(dtype=np.float64)
    T_base = df_robot[["Mx", "My", "Mz"]].to_numpy(dtype=np.float64)

    omega_tcp = np.einsum("nji,nj->ni", R_bt, omega_base)
    T_tcp = SIGNE_COUPLE * np.einsum("nji,nj->ni", R_bt, T_base)
    alpha_tcp = np.einsum("nji,nj->ni", R_bt, alpha_base)

    masque = (
        np.isfinite(omega_tcp).all(axis=1)
        & np.isfinite(alpha_tcp).all(axis=1)
        & np.isfinite(T_tcp).all(axis=1)
    )
    idx = np.flatnonzero(masque)
    if len(idx) < 50:
        raise ValueError("Pas assez d'échantillons valides pour les moindres carrés.")

    A = np.vstack([_bloc_regresseur(omega_tcp[n], alpha_tcp[n]) for n in idx])
    b = T_tcp[idx].reshape(-1)
    theta, _, rang, _ = np.linalg.lstsq(A, b, rcond=None)
    residus = (b - A @ theta).reshape(-1, 3)
    b_mat = b.reshape(-1, 3)
    ss_tot = np.sum((b_mat - b_mat.mean(axis=0)) ** 2, axis=0)
    r2 = 1 - np.sum(residus**2, axis=0) / ss_tot
    rmse = np.sqrt(np.mean(residus**2, axis=0))
    normes = np.linalg.norm(A, axis=0)
    cond = np.linalg.cond(A / np.where(normes > 0, normes, 1))

    Ixx, Iyy, Izz, Ixy, Ixz, Iyz = theta
    I_mat = np.array([[Ixx, Ixy, Ixz], [Ixy, Iyy, Iyz], [Ixz, Iyz, Izz]])
    moments, axes_pr = np.linalg.eigh(I_mat)

    fmt = {"float_kind": lambda x: f"{x: .6f}"}
    lignes = [
        "========== INERTIE (moindres carrés) ==========",
        f"Échantillons utilisés : {len(idx)} / {len(df_robot)}",
        f"Rang : {rang} / 6   |   conditionnement : {cond:.2f}",
        "Matrice d'inertie dans le repère TCP, au CdM (kg·m²) :",
        np.array2string(I_mat, formatter=fmt),
        f"RMSE résiduel (N·m) [Mx My Mz] : {rmse}",
        f"R² [Mx My Mz] : {r2}",
    ]
    if np.any(moments <= 0):
        lignes.append(
            "ATTENTION : matrice non définie positive -> vérifier le signe / le retard."
        )
    lignes += [
        f"Moments principaux (kg·m²) : {moments}",
        "Axes principaux (colonnes, repère TCP) :",
        np.array2string(axes_pr, formatter={"float_kind": lambda x: f"{x: .4f}"}),
    ]
    rapport = "\n".join(lignes)
    print("\n" + rapport)
    (sortie / f"{prefixe}_inertie_resultats.txt").write_text(rapport, encoding="utf-8")

    # ---------- Graphiques (voir graphiques_inertie.py) ----------
    T_pred_tcp = np.full_like(T_tcp, np.nan)
    T_pred_tcp[idx] = (A @ theta).reshape(-1, 3)
    T_pred_base = np.einsum("nij,nj->ni", R_bt, T_pred_tcp)

    tracer_graphiques_inertie(
        temps_loadcell=temps_loadcell,
        temps_robot=temps_robot,
        df=df,
        df_robot=df_robot,
        T_mesure_base=SIGNE_COUPLE * T_base,
        T_modele_base=T_pred_base,
        I_mat=I_mat,
        moments=moments,
        axes_principaux=axes_pr,
        r2=r2,
        rmse=rmse,
        sortie=sortie,
        prefixe=prefixe,
        fs_robot=fs_robot,
        cutoff_hz=CUTOFF_HZ,
        savgol_window=SAVGOL_WINDOW,
        rang=rang,
        cond=cond,
    )

    return {"I_mat": I_mat, "moments_principaux": moments, "r2": r2, "rmse": rmse}


# ============================================================
# 2. ANALYSE AÉRODYNAMIQUE (mesures statiques sur paliers)
# ============================================================

# ---------- Soufflerie ----------
# V_VENT = 8.8  # m/s ; ignorée si le CSV contient une colonne "V_vent"
# RHO = 1.20  # kg/m³

# ---------- Avion ----------
# S_REF = 0.11025  # surface alaire (m²)
# C_REF = 0.1613  # corde moyenne (m)
# B_REF = 0.70  # envergure (m)

# Axes de l'avion (x = droite, y = devant, z = haut) écrits dans le repère TCP :
AXES_AVION_DANS_TCP = np.array(
    [
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ]
)

# Pose de référence = avion à plat, nez face au vent (tous les angles à 0).
ROTVEC_REF = [0, 0, 0]

# La loadcell (déjà tarée, repère base) lit directement la charge aéro.
SIGNE_AERO = +1.0

# ---------- Paliers ----------
T_DEBUT_ANALYSE = 0.0  # s
SEUIL_OMEGA = 0.01  # rad/s : robot considéré immobile en dessous
SEUIL_VITESSE = 0.002  # m/s
DUREE_MIN_PALIER = 0.5  # s
T_STABILISATION = 0.5  # s ignorées au début de chaque palier

# ---------- Modèle statique ----------
REG_CANDIDATS = ["1", "alpha", "beta"]  # ajouter "alpha2" pour une courbure en α
COEFFS = ["CX", "CY", "CZ", "Cl", "Cm", "Cn"]


def _base_vers_tcp(R_bt: np.ndarray, v: np.ndarray) -> np.ndarray:
    """v_tcp = R^T · v_base pour N vecteurs."""
    print(f"R_bt.shape = {R_bt.shape}  |  v.shape = {v.shape}")
    return np.einsum("nji,nj->ni", R_bt, v)


def analyse_aero(
    chemin_csv: str,
    dossier_sortie: str,
    V_VENT: float,
    RHO: float,
    S_REF: float,
    C_REF: float,
    B_REF: float,
) -> dict[str, pd.DataFrame | np.ndarray]:
    sortie = Path(dossier_sortie)
    prefixe = Path(chemin_csv).stem

    AXES = np.asarray(AXES_AVION_DANS_TCP, dtype=float)
    if not (
        np.allclose(AXES.T @ AXES, np.eye(3)) and np.isclose(np.linalg.det(AXES), 1.0)
    ):
        raise ValueError(
            "AXES_AVION_DANS_TCP doit être orthonormée avec un déterminant de +1."
        )

    # ---------- Chargement et filtrage ----------
    df = pd.read_csv(chemin_csv)
    df.columns = _nettoyer_colonnes(df.columns)

    required = ["timestamp"] + CHANNELS + ROBOT_COLUMNS
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(f"Colonnes manquantes dans le CSV : {missing}")

    for c in CHANNELS + ROBOT_COLUMNS + (["V_vent"] if "V_vent" in df.columns else []):
        df[c] = pd.to_numeric(df[c], errors="coerce")

    temps_complet = _temps_depuis_timestamp(df)

    channels_brut = df[CHANNELS].copy()

    valid = df[CHANNELS].notna().all(axis=1).to_numpy()
    if valid.sum() < 10:
        raise ValueError("Pas assez de mesures valides pour filtrer la loadcell.")

    filtered = low_pass_filter(df.loc[valid, CHANNELS].to_numpy(dtype=np.float64))
    for i, c in enumerate(CHANNELS):
        df.loc[valid, c] = filtered[:, i]

    indices_robot = _lignes_robot(df, temps_complet)
    t = temps_complet[indices_robot]
    dfr = df.iloc[indices_robot].copy().reset_index(drop=True)
    print(f"Lignes robot : {len(dfr)}  |  durée : {t[-1]:.1f} s")

    R_bt = Rotation.from_rotvec(
        np.array(dfr[ORIENTATION_COLUMNS], dtype=np.float64)
    ).as_matrix()
    F_tcp_all = SIGNE_AERO * _base_vers_tcp(
        R_bt, dfr[["Fx", "Fy", "Fz"]].to_numpy(dtype=np.float64)
    )
    T_tcp_all = SIGNE_AERO * _base_vers_tcp(
        R_bt, dfr[["Mx", "My", "Mz"]].to_numpy(dtype=np.float64)
    )
    V_all = (
        dfr["V_vent"].to_numpy(dtype=np.float64)
        if "V_vent" in dfr.columns
        else np.full(len(dfr), V_VENT)
    )

    # ---------- Détection des paliers ----------
    calme = (
        (
            np.linalg.norm(dfr[ANGULAR_VELOCITIES].to_numpy(dtype=np.float64), axis=1)
            < SEUIL_OMEGA
        )
        & (
            np.linalg.norm(dfr[LINEAR_VELOCITIES].to_numpy(dtype=np.float64), axis=1)
            < SEUIL_VITESSE
        )
        & (t >= T_DEBUT_ANALYSE)
    )
    bornes = np.flatnonzero(np.diff(np.r_[False, calme, False].astype(int)))
    debuts, fins = bornes[::2], bornes[1::2]

    P = []
    for dd, ff in zip(debuts, fins):
        if t[ff - 1] - t[dd] < DUREE_MIN_PALIER:
            continue
        sel = np.arange(dd, ff)
        sel = sel[t[sel] >= t[dd] + T_STABILISATION]
        if len(sel) < 10:
            continue
        P.append({"sel": sel, "R": Rotation.from_matrix(R_bt[sel]).mean().as_matrix()})

    if not P:
        raise ValueError(
            "Aucun palier détecté : ajuster SEUIL_OMEGA / SEUIL_VITESSE / DUREE_MIN_PALIER."
        )

    R_ref = Rotation.from_rotvec(np.asarray(ROTVEC_REF, dtype=float)).as_matrix()

    # ---------- Calcul par palier ----------
    lignes = []
    for p in P:
        sel, R_i = p["sel"], p["R"]

        F_ser, T_ser = F_tcp_all[sel], T_tcp_all[sel]
        F_tcp_m, T_tcp_m = F_ser.mean(axis=0), T_ser.mean(axis=0)

        F_av, T_av = F_tcp_m @ AXES, T_tcp_m @ AXES
        F_std, T_std = (F_ser @ AXES).std(axis=0), (T_ser @ AXES).std(axis=0)

        R_rel = AXES.T @ R_ref.T @ R_i @ AXES
        lacet, tangage, roulis = Rotation.from_matrix(R_rel).as_euler("ZYX")
        alpha = np.arctan2(R_rel[0, 2], R_rel[0, 0])
        beta = np.arcsin(np.clip(R_rel[0, 1], -1, 1))

        V = float(np.mean(V_all[sel]))
        qS = 0.5 * RHO * V**2 * S_REF
        dims = np.array([qS, qS, qS, qS * B_REF, qS * C_REF, qS * B_REF])
        c = np.r_[F_av, T_av] / dims
        c_std = np.r_[F_std, T_std] / dims
        CX, CY, CZ = c[:3]
        ca, sa, cb, sb = np.cos(alpha), np.sin(alpha), np.cos(beta), np.sin(beta)

        rv = Rotation.from_matrix(R_i).as_rotvec()
        ligne = {
            "t_debut": t[sel[0]],
            "n": len(sel),
            "tangage_deg": np.degrees(tangage),
            "roulis_deg": np.degrees(roulis),
            "lacet_deg": np.degrees(lacet),
            "alpha_deg": np.degrees(alpha),
            "beta_deg": np.degrees(beta),
            "V": V,
            "CL": CX * sa - CZ * ca,
            "CD": -(CX * ca * cb + CY * sb + CZ * sa * cb),
            "CYw": -CX * ca * sb + CY * cb - CZ * sa * sb,
            "rvx": rv[0],
            "rvy": rv[1],
            "rvz": rv[2],
            "Fx_tcp": F_tcp_m[0],
            "Fy_tcp": F_tcp_m[1],
            "Fz_tcp": F_tcp_m[2],
            "Tx_tcp": T_tcp_m[0],
            "Ty_tcp": T_tcp_m[1],
            "Tz_tcp": T_tcp_m[2],
        }
        for nom, val, sd in zip(COEFFS, c, c_std):
            ligne[nom] = val
            ligne[nom + "_std"] = sd
        lignes.append(ligne)

    paliers = pd.DataFrame(lignes)

    cols = [
        "t_debut", "n", "tangage_deg", "roulis_deg", "lacet_deg",
        "alpha_deg", "beta_deg", "CL", "CD", "CYw", "Cl", "Cm", "Cn",
    ]  # fmt: skip
    print(f"\n{len(paliers)} palier(s) détecté(s) :")
    print(paliers[cols].to_string(float_format=lambda x: f"{x: .4f}"))
    paliers.to_csv(sortie / f"{prefixe}_paliers.csv", index=False)

    spans = {n: np.ptp(paliers[n + "_deg"]) for n in ["tangage", "roulis", "lacet"]}
    print(
        "\nAmplitude des angles sur les paliers (°) :",
        {k: round(v, 1) for k, v in spans.items()},
    )
    print("Balayage principal :", max(spans, key=lambda nom: spans[nom]))
    if len(P) >= 2:
        rv_rel = np.array(
            [Rotation.from_matrix(R_ref.T @ p["R"]).as_rotvec() for p in P]
        )
        axe_tcp = np.linalg.svd(rv_rel, full_matrices=False)[2][0]
        print("Axe du balayage, repère TCP   :", np.round(axe_tcp, 3))
        print(
            "Axe du balayage, repère avion :",
            np.round(AXES.T @ axe_tcp, 3),
            "(x = roulis, y = tangage, z = lacet)",
        )

    # ---------- Matrice aéro statique (moindres carrés) ----------
    a_p = np.radians(paliers["alpha_deg"].to_numpy())
    b_p = np.radians(paliers["beta_deg"].to_numpy())
    dispo = {"1": np.ones_like(a_p), "alpha": a_p, "beta": b_p, "alpha2": a_p**2}

    noms = [n for n in REG_CANDIDATS if n == "1" or np.std(dispo[n]) > np.radians(0.05)]
    A = np.column_stack([dispo[n] for n in noms])
    Y = paliers[COEFFS].to_numpy()

    if len(paliers) < len(noms) + 1:
        print(
            f"\nAttention : {len(paliers)} paliers pour {len(noms)} paramètres "
            "-> ajustement exact."
        )

    theta, _, rang, _ = np.linalg.lstsq(A, Y, rcond=None)
    res = Y - A @ theta
    dof = max(len(A) - A.shape[1], 1)
    ss_tot = np.sum((Y - Y.mean(axis=0)) ** 2, axis=0)
    r2 = 1 - np.sum(res**2, axis=0) / np.where(ss_tot > 0, ss_tot, np.nan)
    std_err = np.sqrt(
        np.outer(np.diag(np.linalg.pinv(A.T @ A)), np.sum(res**2, axis=0) / dof)
    )

    M = pd.DataFrame(theta.T, index=COEFFS, columns=noms)
    E = pd.DataFrame(std_err.T, index=COEFFS, columns=noms)

    print("\n========== MATRICE AÉRO STATIQUE ==========")
    print(f"Régresseurs : {noms}   Rang : {rang}/{len(noms)}")
    print("Coefficients (dérivées par radian ; colonne '1' = valeur à α = β = 0) :")
    print(M.to_string(float_format=lambda x: f"{x: .4f}"))
    print("Incertitude (1 sigma) :")
    print(E.to_string(float_format=lambda x: f"{x: .4f}"))
    print("R² :", dict(zip(COEFFS, np.round(r2, 3))))
    M.to_csv(sortie / f"{prefixe}_matrice_aero.csv")
    E.to_csv(sortie / f"{prefixe}_matrice_aero_incertitude.csv")

    tracer_graphiques_aero(
        paliers,
        noms,
        M,
        E,
        r2,
        sortie,
        prefixe,
        ar=B_REF**2 / S_REF,  # optionnel : trace la pente théorique de CL(α)
    )
    # ---------- 7. Loadcell brut vs filtré ----------
    fig = Figure(figsize=(15, 10))
    axes = fig.subplots(3, 2, sharex=True)
    for ax, nom in zip(axes.ravel(), CHANNELS):
        ax.plot(
            temps_complet, channels_brut[nom].to_numpy(),
            label="Raw", alpha=0.55, linewidth=0.8,
        )  # fmt: skip
        ax.plot(
            temps_complet, df[nom].to_numpy(),
            label="Filtered (Butterworth)", linewidth=1.0,
        )  # fmt: skip
        ax.set_ylabel(f"{nom} ({'N' if nom.startswith('F') else 'N·m'})")
        ax.set_title(nom)
        ax.legend()
        ax.grid(True)
    for ax in axes[-1, :]:
        ax.set_xlabel("Time (s)")
    fig.suptitle("Load cell: raw vs filtered measurements", fontsize=14)
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "aero_loadcell_brut_vs_filtre")

    return {"paliers": paliers, "matrice": M, "incertitude": E, "r2": r2}


# ============================================================
# ANALYSE LOADCELL SIMPLE (filtrage + affichage force/moment)
# ============================================================


def analyse_loadcell(
    chemin_csv: str,
    dossier_sortie: str,
    V_VENT: float,
    RHO: float,
    S_REF: float,
    C_REF: float,
    B_REF: float,
) -> dict[str, np.ndarray]:
    sortie = Path(dossier_sortie)
    prefixe = Path(chemin_csv).stem

    # ---------- Chargement ----------
    df = pd.read_csv(chemin_csv)
    df.columns = _nettoyer_colonnes(df.columns)

    required = ["timestamp"] + CHANNELS
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(f"Colonnes manquantes dans le CSV : {missing}")

    for c in CHANNELS:
        df[c] = pd.to_numeric(df[c], errors="coerce")

    t = _temps_depuis_timestamp(df)
    brut = df[CHANNELS].to_numpy(dtype=np.float64)

    # ---------- Filtrage ----------
    valid = np.isfinite(brut).all(axis=1)
    if valid.sum() < 10:
        raise ValueError("Pas assez de mesures valides pour filtrer la loadcell.")

    filtre = np.full_like(brut, np.nan)
    filtre[valid] = low_pass_filter(brut[valid])

    print(
        f"Mesures : {len(df)}  |  valides : {valid.sum()}  |  durée : {t[-1] - t[0]:.1f} s"
    )

    # ---------- Sauvegarde des données filtrées ----------
    out = pd.DataFrame({"t": t})
    for i, nom in enumerate(CHANNELS):
        out[nom + "_brut"] = brut[:, i]
        out[nom + "_filtre"] = filtre[:, i]
    out.to_csv(sortie / f"{prefixe}_loadcell_filtre.csv", index=False)

    # ---------- Graphique ----------
    fig = Figure(figsize=(15, 10))
    axes = fig.subplots(3, 2, sharex=True)
    for ax, (i, nom) in zip(axes.ravel(), enumerate(CHANNELS)):
        ax.plot(t, brut[:, i], label="Raw", alpha=0.5, linewidth=0.8)
        ax.plot(t, filtre[:, i], label="Filtered (Butterworth)", linewidth=1.2)
        ax.set_ylabel(f"{nom} ({'N' if nom.startswith('F') else 'N·m'})")
        ax.set_title(nom)
        ax.legend()
        ax.grid(True)
    for ax in axes[-1, :]:
        ax.set_xlabel("Time (s)")
    fig.suptitle("Load cell: forces and moments", fontsize=14)
    fig.tight_layout()
    _enregistrer(fig, sortie, prefixe, "loadcell_forces_moments")

    return {"t": t, "brut": brut, "filtre": filtre}
