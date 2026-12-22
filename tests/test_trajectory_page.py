"""SuiviTrajectoire : parcours des points chargés ou ajoutés, point par point."""

from collections.abc import Iterator
from pathlib import Path
from ur5_plateform.ui import trajectory_page
from ur5_plateform.ui.trajectory_page import SuiviTrajectoire
import pytest

# Au plus 4 décimales : la page arrondit chaque pose envoyée
POINTS = [[i / 10, 0.2, 0.3, 0.0, 3.14, 0.0] for i in range(5)]


@pytest.fixture
def shown(monkeypatch) -> list[str]:
    """Titres des QMessageBox affichées (aucune fenêtre ne s'ouvre)."""
    titles: list[str] = []
    for kind in ("warning", "information", "critical"):
        monkeypatch.setattr(
            trajectory_page.QMessageBox,
            kind,
            lambda parent, title, text, *a, **k: titles.append(title),
        )
    return titles


@pytest.fixture
def page(qapp, shown) -> Iterator[SuiviTrajectoire]:
    p = SuiviTrajectoire()
    yield p
    p.deleteLater()


def emitted(page: SuiviTrajectoire) -> list[tuple]:
    moves: list[tuple] = []
    page.action_requested.connect(moves.append)
    return moves


def load_csv(
    page: SuiviTrajectoire,
    monkeypatch: pytest.MonkeyPatch,
    path: Path,
    points: list[list[float]],
) -> None:
    lines = ["X,Y,Z,Rx,Ry,Rz", *(",".join(str(v) for v in p) for p in points)]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    monkeypatch.setattr(
        trajectory_page.QFileDialog,
        "getOpenFileName",
        lambda *a, **k: (str(path), ""),
    )
    page.ouvrir_explorateur()


def test_start_without_points_warns_instead_of_crashing(page, shown) -> None:
    moves = emitted(page)

    page.lancer_robot()

    assert moves == []
    assert len(shown) == 1


def test_points_are_visited_in_order_then_restart(page, monkeypatch, tmp_path) -> None:
    load_csv(page, monkeypatch, tmp_path / "t.csv", POINTS[:2])
    moves = emitted(page)

    for _ in range(3):
        page.lancer_robot()

    assert [m[1] for m in moves] == [POINTS[0], POINTS[1], POINTS[0]]


def test_loading_a_file_restarts_at_its_first_point(
    page, monkeypatch, tmp_path
) -> None:
    load_csv(page, monkeypatch, tmp_path / "long.csv", POINTS)
    for _ in range(3):  # arrêté au milieu du premier fichier
        page.lancer_robot()
    load_csv(page, monkeypatch, tmp_path / "short.csv", POINTS[3:])
    moves = emitted(page)

    page.lancer_robot()

    assert [m[1] for m in moves] == [POINTS[3]]


def test_progress_is_per_page() -> None:
    assert "index" not in vars(SuiviTrajectoire)  # pas d'état partagé entre instances


def test_malformed_point_is_not_sent(page, shown) -> None:
    """Garde-fou : le chargement et l'ajout ne produisent que des points à 6 valeurs."""
    page.points_charges = [[0.1, 0.2, 0.3]]
    moves = emitted(page)

    page.lancer_robot()

    assert moves == []
    assert shown == ["Erreur de lecture"]


def test_adding_a_point_needs_a_robot_pose(page, shown) -> None:
    page.ajouter_point()  # aucun état robot reçu
    page.update_state([0.5, 0.2, 0.3, 0.0, 3.14, 0.0], [0.0] * 6)
    page.ajouter_point()

    assert shown == ["Erreur"]
    assert page.points_charges == [[0.5, 0.2, 0.3, 0.0, 3.14, 0.0]]
