"""LoadcellPage : affichage live (filtre, libellés, graphe) dans un Qt sans fenêtre.

La page reçoit des lots d'échantillons (tous ceux arrivés depuis le dernier
tick d'affichage) et non plus une lecture par tick.
"""

from numpy.testing import assert_allclose
from test_loadcell_processing import legacy_low_pass
import math
import numpy as np
import pytest

CHANNELS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
RATE_HZ = 1000


@pytest.fixture
def page(qapp):
    from ur5_plateform.ui.loadcell_page import LoadcellPage

    p = LoadcellPage()
    yield p
    p.deleteLater()


def batches(rng, n_batches, sizes=(37, 41, 1, 40, 52)):
    """Flux à 1 kHz découpé en lots de tailles variées, temps capteur continu."""
    out, k = [], 0
    for i in range(n_batches):
        n = sizes[i % len(sizes)]
        t = (k + np.arange(n)) / RATE_HZ
        out.append((t, rng.normal(scale=5, size=(n, 6))))
        k += n
    return out


def curve_data(page, channel):
    x, y = page.curves[channel].xData, page.curves[channel].yData
    return (np.array([]), np.array([])) if x is None else (x, y)


@pytest.mark.parametrize("filter_enabled", [True, False])
def test_every_sample_is_filtered_at_sensor_rate_and_plotted(page, rng, filter_enabled):
    page.filter_checkbox.setChecked(filter_enabled)
    data = batches(rng, 30)

    for t, w in data:
        page.update_samples(t, w)

    t_all = np.concatenate([t for t, _ in data])
    w_all = np.vstack([w for _, w in data])
    if filter_enabled:  # comme l'ancien filtre, mais à chaque échantillon à 1 kHz
        state = {c: None for c in CHANNELS}
        w_all = np.array([legacy_low_pass(state, row, RATE_HZ) for row in w_all])
    assert [page.reading_labels[c].text() for c in CHANNELS] == [f"{v:.3f}" for v in w_all[-1]]
    for i, c in enumerate(CHANNELS):
        x, y = curve_data(page, c)
        assert_allclose(x, t_all)
        assert_allclose(y, w_all[:, i], rtol=1e-12, atol=1e-12)


def test_plot_keeps_last_ten_seconds_against_device_time(page):
    n = 12_345
    t = np.arange(n) / RATE_HZ
    page.filter_checkbox.setChecked(False)
    for chunk in np.array_split(np.arange(n), 300):
        page.update_samples(t[chunk], np.full((len(chunk), 6), float(chunk[-1])))

    x, _ = curve_data(page, "Fx")
    assert len(x) == page.PLOT_WINDOW_S * RATE_HZ
    assert x[0] == pytest.approx((n - 10_000) / RATE_HZ)
    assert x[-1] == pytest.approx((n - 1) / RATE_HZ)


def test_curves_are_cheap_to_redraw(page):
    """6 x 10 000 points redessinés à 25 Hz : sous-échantillonnage par pics et
    trait fin (un trait de 2 px coûtait plus que le budget de 40 ms)."""
    for curve in page.curves.values():
        assert curve.opts["autoDownsample"]
        assert curve.opts["downsampleMethod"] == "peak"
        assert curve.opts["clipToView"]
        assert curve.opts["pen"].widthF() <= 1


def test_hidden_page_updates_history_but_does_not_draw(page, rng):
    (t, w), (t2, w2) = batches(rng, 2)

    page.update_samples(t, w, draw=False)

    assert page.history.count == len(t)
    assert len(curve_data(page, "Fx")[0]) == 0
    assert page.reading_labels["Fx"].text() == "—"

    page.update_samples(t2, w2)  # la page redevient visible : tout l'historique
    assert len(curve_data(page, "Fx")[0]) == len(t) + len(t2)


def test_display_filter_cutoff_matches_its_setting(page):
    """Bogue 6 corrigé : la coupure ne dépend plus de la cadence d'affichage.

    Réponse à un échelon d'un 1er ordre : 1 - exp(-1) après tau = 1 / (2 pi fc).
    """
    page.update_samples(np.array([0.0]), np.zeros((1, 6)))
    tau_samples = round(RATE_HZ / (2 * math.pi * page.FILTER_CUTOFF_HZ))
    t = np.arange(1, tau_samples + 1) / RATE_HZ
    for chunk in np.array_split(np.arange(tau_samples), 5):  # par lots, comme le timer
        page.update_samples(t[chunk], np.ones((len(chunk), 6)))

    assert float(page.reading_labels["Fx"].text()) == pytest.approx(1 - math.exp(-1), abs=0.01)


def test_toggling_filter_resets_its_state(page):
    page.update_samples(np.array([0.0]), np.zeros((1, 6)))
    page.filter_checkbox.setChecked(False)
    page.filter_checkbox.setChecked(True)

    page.update_samples(np.array([0.001]), np.full((1, 6), 10.0))

    assert page.reading_labels["Fx"].text() == "10.000"


def test_clear_history_on_reconnect(page, rng):
    ((t, w),) = batches(rng, 1)
    page.update_samples(t, w)

    page.clear_history()

    assert page.history.count == 0
    page.update_samples(np.array([0.0]), np.full((1, 6), 3.0))  # filtre réinitialisé
    assert page.reading_labels["Fx"].text() == "3.000"
    assert len(curve_data(page, "Fx")[0]) == 1


def test_hidden_channel_hides_curve(page):
    page.channel_checkboxes["Mz"].setChecked(False)
    assert not page.curves["Mz"].isVisible()
