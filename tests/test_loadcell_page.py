"""LoadcellPage : affichage live (filtre, libellés, graphe) dans un Qt sans fenêtre."""

from numpy.testing import assert_allclose
from test_loadcell_processing import legacy_low_pass
import numpy as np
import pytest

CHANNELS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]


@pytest.fixture
def page(qapp):
    from ur5_plateform.ui.loadcell_page import LoadcellPage

    p = LoadcellPage()
    yield p
    p.deleteLater()


def legacy_display(readings, hz, trail_length, filter_enabled=True):
    """Ce que l'ancien update_reading affichait : libellés et données des courbes."""
    state = {c: None for c in CHANNELS}
    time_history, history = [], {c: [] for c in CHANNELS}
    labels = None
    for i, reading in enumerate(readings, start=1):
        if filter_enabled:
            reading = legacy_low_pass(state, reading, hz)
        labels = [f"{v:.3f}" for v in reading]
        time_history = (time_history + [i])[-trail_length:]
        for c, v in zip(CHANNELS, reading):
            history[c] = (history[c] + [v])[-trail_length:]
    return labels, time_history, history


def displayed(page):
    labels = [page.reading_labels[c].text() for c in CHANNELS]
    curves = {c: page.curves[c].getData() for c in CHANNELS}
    return labels, curves


@pytest.mark.parametrize("high_hz", [False, True])
@pytest.mark.parametrize("filter_enabled", [True, False])
def test_update_reading_matches_legacy(page, rng, high_hz, filter_enabled):
    page.frequency_checkbox.setChecked(high_hz)
    page.filter_checkbox.setChecked(filter_enabled)
    readings = [tuple(rng.normal(scale=5, size=6)) for _ in range(page.TRAIL_LENGTH + 37)]

    for r in readings:
        page.update_reading(r)

    labels, x, history = legacy_display(
        readings, 400 if high_hz else 100, page.TRAIL_LENGTH, filter_enabled
    )
    shown_labels, curves = displayed(page)
    assert shown_labels == labels
    for c in CHANNELS:
        cx, cy = curves[c]
        assert_allclose(cx, x)
        assert_allclose(cy, history[c], rtol=1e-12)


def test_toggling_filter_resets_its_state(page):
    page.update_reading((0.0,) * 6)
    page.filter_checkbox.setChecked(False)
    page.filter_checkbox.setChecked(True)

    page.update_reading((10.0,) * 6)

    assert page.reading_labels["Fx"].text() == "10.000"


def test_hidden_channel_hides_curve(page):
    page.channel_checkboxes["Mz"].setChecked(False)
    assert not page.curves["Mz"].isVisible()


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Bogue connu : update_reading est appelé par gui_timer (80 ms = 12.5 Hz) "
        "mais le filtre d'affichage suppose 100 Hz (400 Hz en haute fréquence) : "
        "la coupure réelle est ~8x plus basse que FILTER_CUTOFF_HZ."
    ),
)
def test_display_filter_rate_matches_refresh_rate(qapp):
    from ur5_plateform.ui.main_window import MainWindow

    win = MainWindow()
    try:
        refresh_hz = 1000 / win.gui_timer.interval()
        assumed_hz = 400 if win.loadcell_page.frequency_checkbox.isChecked() else 100
        assert refresh_hz == pytest.approx(assumed_hz)
    finally:
        win.deleteLater()
