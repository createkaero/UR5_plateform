"""MainWindow : traitement des résultats de calibration (passe à vide, puis objet).

Vrai MainWindow dans un Qt sans fenêtre ; les boîtes de dialogue modales
sont remplacées par un enregistreur et le robot par un faux rtde_c.
"""

from PyQt6.QtCore import QObject
from collections.abc import Iterator
from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from numpy.testing import assert_allclose
from scipy.spatial.transform import Rotation as R
from types import SimpleNamespace
from ur5_plateform.compensation import CalibrationResult
from ur5_plateform.compensation import GravityModel
from ur5_plateform.loadcell_processing import compensate
from ur5_plateform.qt_signal import Signal
from ur5_plateform.robot_state import RobotState
from ur5_plateform.ui.main_window import MainWindow
import numpy as np
import pytest

EMPTY = GravityModel(
    np.array([1.5, -0.7, 3.2]),
    np.array([0.0, 0.0, -9.81 * 0.40]),
    np.array([0.05, -0.12, 0.02]),
    np.array([0.0, 0.001, 0.015]),
)
PAYLOAD = GravityModel(
    np.zeros(3),
    np.array([0.0, 0.0, -9.81 * 1.25]),
    np.zeros(3),
    np.array([0.006, -0.010, 0.060]),
)
# Rotation identifiée par la passe à vide (différente de la valeur par défaut)
R_CALIB = R.from_rotvec([0.02, -0.03, 0.05]).as_matrix()
EMPTY_RESULT = CalibrationResult(R_CALIB, EMPTY)
PAYLOAD_RESULT = CalibrationResult(R_CALIB, PAYLOAD)


class FakeCalibThread(QObject):
    failed = Signal(str)

    calls: list[str | tuple[str, bool]]
    second_pass: bool

    def __init__(self) -> None:
        super().__init__()
        self.calls = []
        self.second_pass = False

    def wait(self, *args: object) -> None:
        self.calls.append("wait")

    def start(self) -> None:
        self.calls.append(("start", self.second_pass))

    def isRunning(self) -> bool:
        return False


@pytest.fixture
def window(qapp, monkeypatch) -> Iterator[tuple[MainWindow, list[str]]]:
    from ur5_plateform.ui import main_window

    messages: list[str] = []
    monkeypatch.setattr(
        main_window.QMessageBox,
        "warning",
        lambda parent, title, text, *a, **k: messages.append(text),
    )
    win = main_window.MainWindow()
    win.rtde_c = SimpleNamespace(tcp_calls=[])
    win.rtde_c.setTcp = lambda pose: win.rtde_c.tcp_calls.append(list(pose))
    monkeypatch.setattr(win, "calib", FakeCalibThread(), raising=False)
    # Faux workers (sans thread) à la place des vrais : même interface vue par MainWindow
    monkeypatch.setattr(win, "receive_worker", FakeReceiveWorker())
    loadcell_worker = FakeLoadcellWorker()
    loadcell_worker.publish((1.0, 2.0, 3.0, 0.1, 0.2, 0.3))
    monkeypatch.setattr(win, "loadcell_worker", loadcell_worker)
    yield win, messages
    win.rtde_c = None
    win.deleteLater()


def test_empty_pass_stores_params_and_starts_second_pass(window) -> None:
    win, messages = window

    win._on_calibration_data(EMPTY_RESULT)

    cfg = win.compensation
    assert cfg.empty is EMPTY
    assert_allclose(cfg.R_lc_to_tcp, R_CALIB)
    assert win.loadcell_worker.compensation is cfg  # transmise au thread loadcell
    assert win.calibration_a_vide_faite
    assert win.calib.calls == ["wait", ("start", True)]
    assert not cfg.active  # pas encore : il faut la 2e passe
    assert len(messages) == 2


def test_new_calibration_suspends_previous_compensation(window) -> None:
    """Sinon l'ancien objet serait compensé avec la nouvelle passe à vide."""
    win, _ = window
    win._on_calibration_data(EMPTY_RESULT)
    win._on_calibration_data(PAYLOAD_RESULT)
    assert win.compensation.active

    win.calibration_a_vide_faite = False  # nouvelle calibration demandée
    win._on_calibration_data(EMPTY_RESULT)

    assert not win.compensation.active
    assert win.compensation.payload is None


def test_second_pass_finishes_calibration(window) -> None:
    win, messages = window
    win._on_calibration_data(EMPTY_RESULT)
    messages.clear()

    win._on_calibration_data(PAYLOAD_RESULT)

    cfg = win.compensation
    r2 = PAYLOAD.r
    assert cfg.empty is EMPTY and cfg.payload is PAYLOAD
    assert_allclose(cfg.cog, r2)
    assert cfg.active
    assert win.loadcell_worker.compensation is cfg

    # TCP au centre de masse (repère TCP, +37 mm en z), ajouté et appliqué
    cog_tcp = R_CALIB @ r2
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


def test_readings_are_compensated_after_calibration(window) -> None:
    """Le vrai traitement du thread loadcell, avec la configuration de la fenêtre."""
    from ur5_plateform.loadcell import LoadcellWorker
    from ur5_plateform.m8128 import Frame

    win, _ = window
    win._on_calibration_data(EMPTY_RESULT)
    win._on_calibration_data(PAYLOAD_RESULT)
    pose = (0.2, 0.1, 0.8, 0.3, -0.2, 0.1)
    worker = LoadcellWorker(
        "host", 0, robot_state=lambda: RobotState(0.0, pose, (0.0,) * 6, (0.0,) * 6)
    )
    worker.compensation = win.compensation
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)

    worker._handle_sample(0.0, Frame(1, reading), 0)

    latest = worker.latest
    assert latest is not None
    assert_allclose(latest.wrench, compensate(reading, pose, win.compensation))
    assert not np.allclose(latest.wrench, reading)
    assert latest.raw == reading
