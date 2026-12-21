"""LoadcellPage : affichage live (filtre, libellés, graphe) dans un Qt sans fenêtre.

La page reçoit des lots d'échantillons (tous ceux arrivés depuis le dernier
tick d'affichage) et non plus une lecture par tick.
"""

from PyQt6.QtGui import QPen
from collections.abc import Iterator
from collections.abc import Sequence
from numpy.testing import assert_allclose
from test_loadcell_processing import legacy_low_pass
from test_loadcell_processing import reference_block_mean
from ur5_plateform.ui.loadcell_page import LoadcellPage
import math
import numpy as np
import pytest

CHANNELS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
RATE_HZ = 1000


@pytest.fixture
def page(qapp) -> Iterator[LoadcellPage]:
    p = LoadcellPage()
    yield p
    p.deleteLater()


def batches(
    rng: np.random.Generator, n_batches: int, sizes: Sequence[int] = (37, 41, 1, 40, 52)
) -> list[tuple[np.ndarray, np.ndarray]]:
    """Flux à 1 kHz découpé en lots de tailles variées, temps capteur continu."""
    out, k = [], 0
    for i in range(n_batches):
        n = sizes[i % len(sizes)]
        t = (k + np.arange(n)) / RATE_HZ
        out.append((t, rng.normal(scale=5, size=(n, 6))))
        k += n
    return out


def curve_data(page: LoadcellPage, channel: str) -> tuple[np.ndarray, np.ndarray]:
    x, y = page.curves[channel].xData, page.curves[channel].yData
    if x is None:
        return np.array([]), np.array([])
    assert y is not None  # xData et yData sont posés ensemble
    return x, y


@pytest.mark.parametrize("filter_enabled", [True, False])
def test_every_sample_is_filtered_at_sensor_rate_and_plotted(
    page, rng, filter_enabled
) -> None:
    page.filter_checkbox.setChecked(filter_enabled)
    data = batches(rng, 30)

    for t, w in data:
        page.update_samples(t, w)

    t_all = np.concatenate([t for t, _ in data])
    w_all = np.vstack([w for _, w in data])
    if filter_enabled:  # comme l'ancien filtre, mais à chaque échantillon à 1 kHz
        state: dict[str, float | None] = {c: None for c in CHANNELS}
        w_all = np.array([legacy_low_pass(state, row, RATE_HZ) for row in w_all])
    assert [page.reading_labels[c].text() for c in CHANNELS] == [
        f"{v:.3f}" for v in w_all[-1]
    ]
    history_t, history_w = page.history.view()
    assert_allclose(history_t, t_all)
    assert_allclose(history_w, w_all, rtol=1e-12, atol=1e-12)
    latest = t_all[-1]
    if filter_enabled:  # graphe : moyennes de 20 échantillons filtrés
        t_all, w_all = reference_block_mean(t_all, w_all, 20, 0)
    for i, c in enumerate(CHANNELS):
        x, y = curve_data(page, c)
        assert_allclose(x, t_all - latest, atol=1e-12)  # relatif au dernier échantillon
        assert_allclose(y, w_all[:, i], rtol=1e-12, atol=1e-12)


def test_plot_keeps_last_ten_seconds_on_a_fixed_axis(page) -> None:
    """Temps relatif au dernier échantillon, axe x fixe de -10 à 0 s : il ne
    défile pas, donc pyqtgraph ne le reconstruit pas à chaque tick."""
    n = 12_345
    t = 1000.0 + np.arange(n) / RATE_HZ  # temps capteur quelconque
    page.filter_checkbox.setChecked(False)
    for chunk in np.array_split(np.arange(n), 300):
        page.update_samples(t[chunk], np.full((len(chunk), 6), float(chunk[-1])))

    x, y = curve_data(page, "Fx")
    assert len(x) == page.PLOT_WINDOW_S * RATE_HZ
    assert x[0] == pytest.approx(-9.999) and x[-1] == 0.0
    assert y[-1] == n - 1
    view = page.plot_widget.getViewBox()
    assert view.viewRange()[0] == pytest.approx([-page.PLOT_WINDOW_S, 0])
    assert not view.autoRangeEnabled()[0]
    assert view.autoRangeEnabled()[1]  # y suit toujours les données


def test_labels_update_without_redrawing_the_plot(page, rng) -> None:
    (t, w), (t2, w2) = batches(rng, 2)
    page.filter_checkbox.setChecked(False)
    page.update_samples(t, w)

    page.update_samples(t2, w2, plot=False)

    assert page.reading_labels["Fx"].text() == f"{w2[-1, 0]:.3f}"
    assert len(curve_data(page, "Fx")[0]) == len(t)  # graphe inchangé
    assert page.history.count == len(t) + len(t2)


def drawn_style(page: LoadcellPage) -> set[tuple[float, bool]]:
    """(largeur du trait, anticrénelage) réellement passés aux courbes tracées."""
    style = set()
    for c in page.curves.values():
        pen = c.curve.opts["pen"]
        assert isinstance(pen, QPen)  # pyqtgraph y garde le QPen de mkPen()
        style.add((pen.widthF(), c.curve.opts["antialias"]))
    return style


def test_curve_style_follows_filter(page) -> None:
    """Budget de 40 ms pour 6 courbes : 2 px sans anticrénelage pour les 500
    moyennes (filtre actif), 1 px anticrénelé pour les 10 000 points sinon
    (un trait de 2 px y coûtait 60 à 150 ms)."""
    assert page.filter_checkbox.isChecked()  # par défaut
    page.update_samples(
        np.arange(3) / RATE_HZ, np.ones((3, 6))
    )  # sans données, rien n'est tracé
    assert drawn_style(page) == {(2.0, False)}

    page.filter_checkbox.setChecked(False)
    assert drawn_style(page) == {(1.0, True)}

    page.filter_checkbox.setChecked(True)
    assert drawn_style(page) == {(2.0, False)}
    assert all(c.opts["clipToView"] for c in page.curves.values())
    assert [c.opts["pen"].color().name() for c in page.curves.values()] == [
        col.lower() for col in page.COLORS
    ]


def test_filtered_window_plots_500_stable_means(page) -> None:
    """Fenêtre pleine : ~500 points, et les moyennes déjà tracées ne bougent
    pas quand la fenêtre défile (blocs alignés sur l'indice absolu)."""
    n = 12_345
    t = np.arange(n + 37) / RATE_HZ
    w = np.sin(2 * np.pi * 0.7 * t)[:, None] * np.arange(1, 7)
    for chunk in np.array_split(np.arange(n), 300):
        page.update_samples(t[chunk], w[chunk])
    x0, y0 = curve_data(page, "Fz")

    page.update_samples(t[n:], w[n:])
    x1, y1 = curve_data(page, "Fz")

    assert len(x0) in (500, 501) and len(x1) in (500, 501)
    x0, x1 = np.round(x0 + t[n - 1], 9), np.round(x1 + t[-1], 9)  # temps absolu
    common = np.intersect1d(x0[1:-1], x1[1:-1])  # blocs complets des deux vues
    assert len(common) > 490
    assert_allclose(y1[np.isin(x1, common)], y0[np.isin(x0, common)], rtol=0, atol=0)


def test_full_window_draws_about_two_points_per_pixel_and_keeps_peaks(
    page, qapp
) -> None:
    """Le sous-échantillonnage doit réellement réduire les 10 000 points (le
    réglage par défaut de pyqtgraph n'en retirait aucun), sans perdre de pics."""
    page.resize(1600, 900)
    page.show()
    qapp.processEvents()
    n = page.PLOT_WINDOW_S * RATE_HZ
    t = np.arange(n) / RATE_HZ
    wrench = np.zeros((n, 6))
    wrench[4321, 0] = 50.0  # pic d'un seul échantillon
    wrench[7777, 0] = -30.0
    page.filter_checkbox.setChecked(False)

    page.update_samples(t, wrench)
    qapp.processEvents()

    curve = page.curves["Fx"]
    width_px = curve.getViewBox().width()
    drawn_x, drawn_y = curve.curve.getData()  # ce qui est réellement dessiné
    assert width_px > 200
    assert len(drawn_x) <= 2.5 * width_px < n
    assert drawn_y.max() == 50.0 and drawn_y.min() == -30.0
    page.hide()


def test_hidden_page_updates_history_but_does_not_draw(page, rng) -> None:
    page.filter_checkbox.setChecked(False)  # un point par échantillon
    (t, w), (t2, w2) = batches(rng, 2)

    page.update_samples(t, w, draw=False)

    assert page.history.count == len(t)
    assert len(curve_data(page, "Fx")[0]) == 0
    assert page.reading_labels["Fx"].text() == "—"

    page.update_samples(t2, w2)  # la page redevient visible : tout l'historique
    assert len(curve_data(page, "Fx")[0]) == len(t) + len(t2)


def test_display_filter_cutoff_matches_its_setting(page) -> None:
    """Bogue 6 corrigé : la coupure ne dépend plus de la cadence d'affichage.

    Réponse à un échelon d'un 1er ordre : 1 - exp(-1) après tau = 1 / (2 pi fc).
    """
    page.update_samples(np.array([0.0]), np.zeros((1, 6)))
    tau_samples = round(RATE_HZ / (2 * math.pi * page.FILTER_CUTOFF_HZ))
    t = np.arange(1, tau_samples + 1) / RATE_HZ
    for chunk in np.array_split(np.arange(tau_samples), 5):  # par lots, comme le timer
        page.update_samples(t[chunk], np.ones((len(chunk), 6)))

    assert float(page.reading_labels["Fx"].text()) == pytest.approx(
        1 - math.exp(-1), abs=0.01
    )


def test_toggling_filter_resets_its_state(page) -> None:
    page.update_samples(np.array([0.0]), np.zeros((1, 6)))
    page.filter_checkbox.setChecked(False)
    page.filter_checkbox.setChecked(True)

    page.update_samples(np.array([0.001]), np.full((1, 6), 10.0))

    assert page.reading_labels["Fx"].text() == "10.000"


def test_clear_history_on_reconnect(page, rng) -> None:
    ((t, w),) = batches(rng, 1)
    page.update_samples(t, w)

    page.clear_history()

    assert page.history.count == 0
    page.update_samples(np.array([0.0]), np.full((1, 6), 3.0))  # filtre réinitialisé
    assert page.reading_labels["Fx"].text() == "3.000"
    assert len(curve_data(page, "Fx")[0]) == 1


def test_hidden_channel_hides_curve(page) -> None:
    page.channel_checkboxes["Mz"].setChecked(False)
    assert not page.curves["Mz"].isVisible()
