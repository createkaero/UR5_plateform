"""MainWindow : traitement des résultats de calibration (passe à vide, puis objet).

Vrai MainWindow dans un Qt sans fenêtre ; les boîtes de dialogue modales
sont remplacées par un enregistreur et le robot par un faux rtde_c.
"""

from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from numpy.testing import assert_allclose
from PyQt6.QtCore import QObject
from PyQt6.QtCore import pyqtSignal
from types import SimpleNamespace
from ur5_plateform import config
import numpy as np
import pytest

EMPTY = (
    np.array([1.5, -0.7, 3.2]),
    np.array([0.0, 0.0, -9.81 * 0.40]),
    np.array([0.05, -0.12, 0.02]),
    np.array([0.0, 0.001, 0.015]),
)
PAYLOAD = (
    np.zeros(3),
    np.array([0.0, 0.0, -9.81 * 1.25]),
    np.zeros(3),
    np.array([0.006, -0.010, 0.060]),
)


class FakeCalibThread(QObject):
    finished = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.calls = []
        self.second_pass = False

    def wait(self, *args):
        self.calls.append("wait")

    def start(self):
        self.calls.append(("start", self.second_pass))

    def isRunning(self):
        return False

    def on_tcp(self, pose, joints, speed):
        pass

    def on_reading(self, data):
        pass


@pytest.fixture
def window(qapp, monkeypatch):
    from ur5_plateform.ui import main_window

    messages = []
    monkeypatch.setattr(
        main_window.QMessageBox,
        "warning",
        lambda parent, title, text, *a, **k: messages.append(text),
    )
    win = main_window.MainWindow()
    win.rtde_c = SimpleNamespace(tcp_calls=[])
    win.rtde_c.setTcp = lambda pose: win.rtde_c.tcp_calls.append(list(pose))
    win.calib = FakeCalibThread()
    win.receive_worker = FakeReceiveWorker()
    win.loadcell_worker = FakeLoadcellWorker()
    win.wrench_processor.process((1.0, 2.0, 3.0, 0.1, 0.2, 0.3), win._robot_state().pose)
    yield win, messages
    win.rtde_c = None
    win.deleteLater()


def test_empty_pass_stores_params_and_starts_second_pass(window):
    win, messages = window

    win._on_calibration_data(*EMPTY)

    p = win.wrench_processor
    for got, expected in zip((p.empty.b_f, p.empty.w, p.empty.b_t, p.empty.r), EMPTY):
        assert_allclose(got, expected)
    assert win.calibration_a_vide_faite
    assert win.calib.calls == ["wait", ("start", True)]
    assert not p.compensation_active  # pas encore : il faut la 2e passe
    assert len(messages) == 2


def test_second_pass_finishes_calibration(window):
    win, messages = window
    win._on_calibration_data(*EMPTY)
    messages.clear()

    win._on_calibration_data(*PAYLOAD)

    p = win.wrench_processor
    r2 = PAYLOAD[3]
    for got, expected in zip((p.payload.b_f, p.payload.w, p.payload.b_t, p.payload.r), PAYLOAD):
        assert_allclose(got, expected)
    assert_allclose(p.cog, r2)
    assert p.compensation_active

    # TCP au centre de masse (repère TCP, +37 mm en z), ajouté et appliqué
    cog_tcp = config.R_LC_TO_TCP @ r2
    expected_tcp = [*(cog_tcp + [0, 0, 0.037]), 0, 0, 0]
    assert_allclose(win.r_cg_tcp, cog_tcp)
    assert [name for name, _ in win.tcp_list] == ["centre masse objet"]
    assert_allclose(win.tcp_list[0][1], expected_tcp)
    assert len(win.rtde_c.tcp_calls) == 1
    assert_allclose(win.rtde_c.tcp_calls[0], expected_tcp)

    # Les mesures deviennent disponibles, la calibration non
    page = win.loadcell_page
    for btn in (page.tare_btn, page.tangage_btn, page.roulis_btn, page.Yaw_btn):
        assert btn.isEnabled()
    assert not page.take_calibration.isEnabled()

    # Le centre de masse est annoncé en mm
    assert any(f"X = {expected_tcp[0] * 1000}" in m for m in messages)


def test_readings_are_compensated_after_calibration(window):
    win, _ = window
    win._on_calibration_data(*EMPTY)
    win._on_calibration_data(*PAYLOAD)
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)

    win._on_loadcell_reading(reading)

    assert_allclose(win._latest_tared, win.wrench_processor.compensate(reading, win._robot_state().pose))
    assert not np.allclose(win._latest_tared, reading)
