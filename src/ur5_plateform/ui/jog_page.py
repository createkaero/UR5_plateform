"""Page Jog."""

from ..config import ACCELERATION
from ..config import ANGLE_STEP_RAD
from ..config import DEFAULT_JOINT_SPEED_DEG_S
from ..config import DEFAULT_LINEAR_SPEED_MM_S
from ..config import HOME_JOINTS
from ..config import JOINT_LIMITS_RAD
from ..config import MAX_JOINT_SPEED_DEG_S
from ..config import MAX_SPEED_M_S
from ..config import STEP_M
from ..maths import elementary_rotation
from ..maths import matrix_to_rotvec
from ..maths import rotation_matrix_to_euler_xyz
from ..maths import rotvec_to_matrix
from ..maths import ur5_joint_positions
from ..qt_signal import Signal
from PyQt6.QtCore import QTimer
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import QComboBox
from PyQt6.QtWidgets import QDoubleSpinBox
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGridLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QHBoxLayout
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QProgressBar
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QSizePolicy
from PyQt6.QtWidgets import QSlider
from PyQt6.QtWidgets import QTabWidget
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from collections.abc import Iterable
from collections.abc import Sequence
import numpy as np
import pyqtgraph.opengl as gl

# --- PAGE JOG ---


class JogPage(QWidget):
    action_requested = Signal(object)
    freehand_toggled = Signal(bool)
    tcp_selected = Signal(list)
    capture_requested = Signal()
    request_ik = Signal(list)
    CHANNELS = ("X", "Y", "Z", "Rx", "Ry", "Rz")

    current_pose: list[float] | None
    current_joints: list[float] | None
    freehand_active: bool
    busy: bool
    linear_speed_m_s: float
    joint_speed_rad_s: float
    jog_frame: str  # "base" ou "tool"
    control_mode: str  # "position" ou "velocity"
    # (genre "tcp" / "joint", indice d'axe, direction ±1)
    _active_velocity: tuple[str, int, int] | None
    _pending_hold_action: tuple[str, int, int] | None
    tcp_reference_matrix: np.ndarray  # (3, 3)
    hold_timer: QTimer
    tcp_combo: QComboBox
    frame_combo: QComboBox
    mode_combo: QComboBox
    home_btn: QPushButton
    linear_speed_slider: QSlider
    linear_speed_label: QLabel
    joint_speed_slider: QSlider
    joint_speed_label: QLabel
    tabs: QTabWidget
    reading_labels: dict[str, QLabel]
    gl_view: gl.GLViewWidget
    arm_line: gl.GLLinePlotItem
    joint_points: gl.GLScatterPlotItem
    GoTo_point: gl.GLScatterPlotItem
    tcp_jog_buttons: list[QPushButton]
    joint_jog_buttons: list[QPushButton]
    freehand_btn: QPushButton
    spin_boxes: dict[str, QDoubleSpinBox]
    tcp_goto_buttons: list[QPushButton]
    joint_limit_bars: list[QProgressBar]
    joint_limit_labels: list[QLabel]
    tcp_angle_labels: list[QLabel]
    tare_angles_btn: QPushButton
    reset_angles_tare_btn: QPushButton

    def __init__(self, parent: QWidget | None = None) -> None:
        # Stubs PyQt6 6.12 : parent annoté typing.Self au lieu de QWidget | None
        super().__init__(parent)  # pyrefly: ignore[bad-argument-type]
        self.current_pose = None
        self.current_joints = None
        self.freehand_active = False
        self.busy = False

        self.linear_speed_m_s = DEFAULT_LINEAR_SPEED_MM_S / 1000
        self.joint_speed_rad_s = float(np.radians(DEFAULT_JOINT_SPEED_DEG_S))

        self.jog_frame = "base"
        self.control_mode = "position"
        self._active_velocity = None
        self._pending_hold_action = None

        # Orientation de référence utilisée pour le tare
        self.tcp_reference_matrix = np.eye(3)

        self.hold_timer = QTimer(self)
        self.hold_timer.setInterval(150)
        self.hold_timer.timeout.connect(self._on_hold_tick)

        root = QHBoxLayout(self)
        controls = QVBoxLayout()

        top = QHBoxLayout()
        top.addWidget(QLabel("TCP actif :"))

        self.tcp_combo = QComboBox()
        self.tcp_combo.addItem("Par défaut (bride)", [0, 0, 0, 0, 0, 0])
        self.tcp_combo.currentIndexChanged.connect(self._on_tcp_combo_changed)
        top.addWidget(self.tcp_combo, 1)

        top.addWidget(QLabel("Repère :"))

        self.frame_combo = QComboBox()
        self.frame_combo.addItem("Base", "base")
        self.frame_combo.addItem("Outil (TCP)", "tool")
        self.frame_combo.currentIndexChanged.connect(self._on_frame_combo_changed)
        top.addWidget(self.frame_combo)

        top.addWidget(QLabel("Mode :"))

        self.mode_combo = QComboBox()
        self.mode_combo.addItem("Position", "position")
        self.mode_combo.addItem("Vitesse", "velocity")
        self.mode_combo.currentIndexChanged.connect(self._on_mode_combo_changed)
        top.addWidget(self.mode_combo)

        self.home_btn = QPushButton("Go Home")
        self.home_btn.clicked.connect(self._on_home_clicked)
        top.addWidget(self.home_btn)

        controls.addLayout(top)

        speed_box = QGroupBox("Vitesse max")
        speed = QGridLayout(speed_box)
        speed.addWidget(QLabel("Linéaire :"), 0, 0)

        self.linear_speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.linear_speed_slider.setRange(1, int(MAX_SPEED_M_S * 1000))
        self.linear_speed_slider.setValue(DEFAULT_LINEAR_SPEED_MM_S)
        self.linear_speed_slider.valueChanged.connect(self._on_linear_speed_changed)
        speed.addWidget(self.linear_speed_slider, 0, 1)

        self.linear_speed_label = QLabel(f"{DEFAULT_LINEAR_SPEED_MM_S} mm/s")
        speed.addWidget(self.linear_speed_label, 0, 2)

        speed.addWidget(QLabel("Articulaire :"), 1, 0)
        self.joint_speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.joint_speed_slider.setRange(1, MAX_JOINT_SPEED_DEG_S)
        self.joint_speed_slider.setValue(DEFAULT_JOINT_SPEED_DEG_S)
        self.joint_speed_slider.valueChanged.connect(self._on_joint_speed_changed)
        speed.addWidget(self.joint_speed_slider, 1, 1)

        self.joint_speed_label = QLabel(f"{DEFAULT_JOINT_SPEED_DEG_S} °/s")
        speed.addWidget(self.joint_speed_label, 1, 2)
        controls.addWidget(speed_box)

        self.tabs = QTabWidget()
        self.tabs.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred
        )
        self.tabs.addTab(self._build_tcp_tab(), "TCP")
        self.tabs.addTab(self._build_joint_tab(), "Joint")
        self.tabs.addTab(self._build_freehand_tab(), "Freehand")
        self.tabs.addTab(self._build_GoTo_tab(), "Go To")

        controls.addWidget(self.tabs, 1)
        controls.addWidget(self._build_joint_limits_box())

        # LECTURE ET VISUALISATION
        reading = QVBoxLayout()

        box = QGroupBox("Lecture live")
        box.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        grid = QGridLayout(box)
        self.reading_labels = {}

        for i, ch in enumerate(self.CHANNELS):
            axis = QLabel(ch)
            axis.setStyleSheet("font-weight:bold;font-size:16px;")
            grid.addWidget(axis, 0, i)
            lbl = QLabel("—")
            lbl.setFont(QFont("Monospace", 16))
            grid.addWidget(lbl, 1, i)
            self.reading_labels[ch] = lbl

        reading.addWidget(box)
        reading.addWidget(self._build_tcp_angles_box())

        # VUE 3D
        self.gl_view = gl.GLViewWidget()
        self.gl_view.setMinimumSize(0, 0)
        self.gl_view.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding
        )
        self.gl_view.setCameraPosition(distance=3, elevation=20, azimuth=45)

        floor = gl.GLGridItem()
        floor.setSize(1.5, 1.5)
        floor.setSpacing(0.1, 0.1)
        self.gl_view.addItem(floor)

        self.arm_line = gl.GLLinePlotItem(
            pos=np.zeros((7, 3)), color=(0.1, 0.5, 0.9, 1), width=4, antialias=True
        )
        self.gl_view.addItem(self.arm_line)

        self.joint_points = gl.GLScatterPlotItem(
            pos=np.zeros((7, 3)), color=(0.9, 0.2, 0.2, 1), size=10
        )
        self.gl_view.addItem(self.joint_points)

        self.GoTo_point = gl.GLScatterPlotItem(
            pos=[self.spin_boxes[axis].value() for axis in ["X", "Y", "Z"]],
            color=(0.9, 0.2, 0.2, 1),
            size=15,
        )
        self.gl_view.addItem(self.GoTo_point)

        reading.addWidget(self.gl_view)
        root.addLayout(controls, 2)
        root.addLayout(reading, 8)

        self.set_controls_enabled(False)

    # ONGLETS JOG
    def _build_tcp_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        self.tcp_jog_buttons = []
        for i, axis in enumerate(["X", "Y", "Z", "RX", "RY", "RZ"]):
            label = QLabel(axis)
            label.setStyleSheet("font-size:18px;")
            grid.addWidget(label, i, 0)

            minus = QPushButton("−")
            plus = QPushButton("+")
            minus.setStyleSheet("font-size:18px;")
            plus.setStyleSheet("font-size:18px;")
            minus.setMinimumSize(0, 0)
            plus.setMinimumSize(0, 0)

            minus.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

            plus.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

            minus.pressed.connect(lambda a=i: self._on_jog_pressed("tcp", a, -1))
            minus.released.connect(self._on_jog_released)
            plus.pressed.connect(lambda a=i: self._on_jog_pressed("tcp", a, 1))
            plus.released.connect(self._on_jog_released)
            grid.addWidget(minus, i, 1)
            grid.addWidget(plus, i, 2)
            self.tcp_jog_buttons += [minus, plus]

        return w

    def _build_joint_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)

        self.joint_jog_buttons = []

        for i in range(6):
            label = QLabel(f"J{i + 1}")
            label.setStyleSheet("font-size:18px;")
            grid.addWidget(label, i, 0)
            minus = QPushButton("−")
            plus = QPushButton("+")
            minus.setStyleSheet("font-size:18px;")
            plus.setStyleSheet("font-size:18px;")

            minus.setMinimumSize(0, 0)
            plus.setMinimumSize(0, 0)

            minus.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

            plus.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

            minus.pressed.connect(lambda a=i: self._on_jog_pressed("joint", a, -1))
            minus.released.connect(self._on_jog_released)
            plus.pressed.connect(lambda a=i: self._on_jog_pressed("joint", a, 1))
            plus.released.connect(self._on_jog_released)
            grid.addWidget(minus, i, 1)
            grid.addWidget(plus, i, 2)
            self.joint_jog_buttons += [minus, plus]

        return w

    def _build_freehand_tab(self) -> QWidget:
        w = QWidget()
        layout = QVBoxLayout(w)
        info = QLabel(
            "En mode freehand, le robot relâche ses freins "
            "et compense la gravité — tu peux le déplacer "
            "directement à la main.\n"
            "Désactive le mode avant de reprendre le contrôle logiciel."
        )
        info.setWordWrap(True)
        layout.addWidget(info)

        self.freehand_btn = QPushButton("Activer le mode freehand")
        self.freehand_btn.setCheckable(True)
        self.freehand_btn.clicked.connect(self._on_freehand_toggled)
        layout.addWidget(self.freehand_btn)
        layout.addStretch()

        return w

    def _build_GoTo_tab(self) -> QWidget:
        w = QWidget()

        form = QFormLayout(w)

        self.spin_boxes = {}
        self.tcp_goto_buttons = []
        for axis in ["X", "Y", "Z", "RX", "RY", "RZ"]:
            spin = QDoubleSpinBox()
            spin.setDecimals(4)
            spin.setRange(-3.5, 3.5)
            spin.setSingleStep(0.001)
            form.addRow(f"{axis} :", spin)
            self.spin_boxes[axis] = spin

        button = QPushButton("Capturer la pose actuelle")
        button.clicked.connect(self.capture_requested.emit)
        form.addRow(button)

        button2 = QPushButton("Go To!")
        button2.clicked.connect(self._emit_GoTo_command)
        form.addRow(button2)
        self.tcp_goto_buttons += [button, button2]
        return w

    # --- LIMITES JOINTS ---
    def _build_joint_limits_box(self) -> QGroupBox:
        box = QGroupBox("Angles des joints vs limites")
        grid = QGridLayout(box)
        self.joint_limit_bars = []
        self.joint_limit_labels = []
        for i in range(6):
            grid.addWidget(QLabel(f"J{i + 1}"), i, 0)
            bar = QProgressBar()
            bar.setRange(0, 1000)
            bar.setTextVisible(False)
            grid.addWidget(bar, i, 1)
            lbl = QLabel("— °")
            lbl.setFont(QFont("Monospace", 9))
            lbl.setMinimumWidth(70)
            grid.addWidget(lbl, i, 2)
            self.joint_limit_bars.append(bar)
            self.joint_limit_labels.append(lbl)

        return box

    # --- ORIENTATION TCP ---

    def _build_tcp_angles_box(self) -> QGroupBox:

        box = QGroupBox("Orientation TCP — Rx, Ry, Rz (°)")
        box.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)

        layout = QVBoxLayout(box)
        grid = QGridLayout()
        self.tcp_angle_labels = []

        for i, axis in enumerate(["Rx", "Ry", "Rz"]):
            name = QLabel(axis)
            name.setStyleSheet("font-weight:bold;font-size:16px;")
            grid.addWidget(name, 0, i)
            value = QLabel("0.0°")
            value.setFont(QFont("Monospace", 16))
            grid.addWidget(value, 1, i)
            self.tcp_angle_labels.append(value)

        layout.addLayout(grid)
        row = QHBoxLayout()

        self.tare_angles_btn = QPushButton("Tarer (zéro)")
        self.tare_angles_btn.clicked.connect(self._on_tare_angles_clicked)
        row.addWidget(self.tare_angles_btn)

        self.reset_angles_tare_btn = QPushButton("Réinitialiser")
        self.reset_angles_tare_btn.clicked.connect(self._on_reset_angles_tare_clicked)
        row.addWidget(self.reset_angles_tare_btn)
        layout.addLayout(row)

        return box

    def _on_tare_angles_clicked(self) -> None:
        if self.current_pose is None:
            return
        self.tcp_reference_matrix = rotvec_to_matrix(np.array(self.current_pose[3:6]))
        self._update_tcp_angle_display()

    def _on_reset_angles_tare_clicked(self) -> None:
        self.tcp_reference_matrix = np.eye(3)
        self._update_tcp_angle_display()

    def _update_tcp_angle_display(self) -> None:
        if self.current_pose is None:
            return
        current_R = rotvec_to_matrix(np.array(self.current_pose[3:6]))

        # Orientation actuelle exprimée relativement
        # à l'orientation enregistrée lors du tare.
        R_rel = self.tcp_reference_matrix.T @ current_R
        angles = np.degrees(rotation_matrix_to_euler_xyz(R_rel))
        for label, angle in zip(self.tcp_angle_labels, angles):
            label.setText(f"{angle:+.1f}°")

    # --- COMMANDES JOG ---

    def _on_jog_pressed(self, kind: str, axis_index: int, direction: int) -> None:
        if self.control_mode == "position":
            self._start_hold((kind, axis_index, direction))
        else:
            self._start_velocity(kind, axis_index, direction)

    def _on_jog_released(self) -> None:
        if self.control_mode == "position":
            self._stop_hold()
        else:
            self._stop_velocity()

    def _on_mode_combo_changed(self, index: int) -> None:
        self._stop_hold()
        self._stop_velocity()
        self.control_mode = self.mode_combo.itemData(index)

    def _start_hold(self, action: tuple[str, int, int]) -> None:
        self._pending_hold_action = action
        self._on_hold_tick()
        self.hold_timer.start()

    def _stop_hold(self) -> None:
        self.hold_timer.stop()
        self._pending_hold_action = None

    def _on_hold_tick(self) -> None:
        if self.busy or self._pending_hold_action is None:
            return
        kind, axis_index, direction = self._pending_hold_action
        if kind == "tcp":
            self._emit_tcp_jog(axis_index, direction)
        else:
            self._emit_joint_jog(axis_index, direction)

    # --- JOG TCP POSITION ---

    def _emit_tcp_jog(self, axis_index: int, direction: int) -> None:

        if self.current_pose is None:
            return

        pos = np.array(self.current_pose[:3])
        rv = np.array(self.current_pose[3:])
        R = rotvec_to_matrix(rv)

        if axis_index < 3:
            delta = np.zeros(3)
            delta[axis_index] = direction * STEP_M
            if self.jog_frame == "tool":
                delta = R @ delta
            new_pos = pos + delta
            new_rv = rv

        else:
            Rdelta = elementary_rotation(axis_index - 3, direction * ANGLE_STEP_RAD)
            if self.jog_frame == "tool":
                Rnew = R @ Rdelta
            else:
                Rnew = Rdelta @ R
            new_pos = pos
            new_rv = matrix_to_rotvec(Rnew)

        target = [float(v) for v in list(new_pos) + list(new_rv)]

        self.action_requested.emit(
            ("moveL", target, min(self.linear_speed_m_s, MAX_SPEED_M_S), ACCELERATION)
        )

    # -- JOG JOINT ---

    def _emit_joint_jog(self, joint_index: int, direction: int) -> None:
        if self.current_joints is None:
            return
        target = list(self.current_joints)
        target[joint_index] += direction * ANGLE_STEP_RAD
        self.action_requested.emit(
            ("moveJ", target, self.joint_speed_rad_s, ACCELERATION)
        )

    # --- JOG TCP VITESSE ---

    def _start_velocity(self, kind: str, axis_index: int, direction: int) -> None:
        self._active_velocity = (kind, axis_index, direction)
        if kind == "tcp":
            self._emit_tcp_velocity(axis_index, direction)
        else:
            self._emit_joint_velocity(axis_index, direction)

    def _stop_velocity(self) -> None:
        if self._active_velocity is None:
            return
        self._active_velocity = None
        self.action_requested.emit(("speedStop", None, None, None))

    def _emit_tcp_velocity(self, axis_index: int, direction: int) -> None:
        if self.current_pose is None:
            return
        R = rotvec_to_matrix(np.array(self.current_pose[3:]))
        v = np.zeros(6)
        if axis_index < 3:
            local = np.zeros(3)
            local[axis_index] = direction * min(self.linear_speed_m_s, MAX_SPEED_M_S)
            v[:3] = R @ local if self.jog_frame == "tool" else local

        else:
            local = np.zeros(3)
            local[axis_index - 3] = direction * self.joint_speed_rad_s
            v[3:] = R @ local if self.jog_frame == "tool" else local
        self.action_requested.emit(
            ("speedL", [float(x) for x in v], ACCELERATION, None)
        )

    def _emit_joint_velocity(self, joint_index: int, direction: int) -> None:
        v = [0.0] * 6
        v[joint_index] = direction * self.joint_speed_rad_s
        self.action_requested.emit(("speedJ", v, ACCELERATION, None))

    def _emit_GoTo_command(self) -> None:
        pose = [
            self.spin_boxes[axis].value() for axis in ["X", "Y", "Z", "RX", "RY", "RZ"]
        ]
        # Vous calculez les joints correspondants de manière explicite
        self.action_requested.emit(
            ("IKmoveJ", pose, self.joint_speed_rad_s, ACCELERATION)
        )
        # self.request_ik.emit(pose)

    def fill_from_pose(self, pose: Iterable[float]) -> None:
        for axis, value in zip(["X", "Y", "Z", "RX", "RY", "RZ"], pose):
            self.spin_boxes[axis].setValue(value)

    def set_busy(self, busy: bool) -> None:
        self.busy = busy

    def _on_linear_speed_changed(self, value: int) -> None:
        self.linear_speed_m_s = value / 1000
        self.linear_speed_label.setText(f"{value} mm/s")

    def _on_joint_speed_changed(self, value: int) -> None:
        self.joint_speed_rad_s = float(np.radians(value))
        self.joint_speed_label.setText(f"{value} °/s")

    def _on_frame_combo_changed(self, index: int) -> None:
        self.jog_frame = self.frame_combo.itemData(index)

    def _on_home_clicked(self) -> None:
        self.action_requested.emit(
            ("moveJ", list(HOME_JOINTS), self.joint_speed_rad_s, ACCELERATION)
        )

    def _on_freehand_toggled(self, checked: bool) -> None:
        self.freehand_active = checked
        self.freehand_btn.setText(
            "Désactiver le mode freehand" if checked else "Activer le mode freehand"
        )
        self.freehand_toggled.emit(checked)
        self._set_jog_buttons_enabled(not checked)

    def _on_tcp_combo_changed(self, index: int) -> None:
        pose = self.tcp_combo.itemData(index)
        if pose is not None:
            self.tcp_selected.emit(pose)

    # --- MISE À JOUR ÉTAT ROBOT ---

    def refresh_tcp_list(
        self, tcp_list: Iterable[tuple[str, Sequence[float] | np.ndarray]]
    ) -> None:
        name = self.tcp_combo.currentText()
        self.tcp_combo.blockSignals(True)
        self.tcp_combo.clear()
        self.tcp_combo.addItem("Par défaut (bride)", [0, 0, 0, 0, 0, 0])

        for n, p in tcp_list:
            self.tcp_combo.addItem(n, p)
        index = self.tcp_combo.findText(name)
        if index >= 0:
            self.tcp_combo.setCurrentIndex(index)
        self.tcp_combo.blockSignals(False)

    def update_state(self, pose: Sequence[float], joints: Sequence[float]) -> None:
        self.current_pose = list(pose)
        self.current_joints = list(joints)
        positions = ur5_joint_positions(joints)
        self.arm_line.setData(pos=positions)
        self.joint_points.setData(pos=positions)
        self.GoTo_point.setData(
            pos=[self.spin_boxes[axis].value() for axis in ["X", "Y", "Z"]]
        )
        self._update_joint_limits(joints)
        self._update_position(pose)
        self._update_tcp_angle_display()

    def _update_position(self, pose: Iterable[float]) -> None:
        for ch, value in zip(self.CHANNELS, pose):
            self.reading_labels[ch].setText(f"{value:.3f}")

    def _update_joint_limits(self, joints: Iterable[float]) -> None:
        for i, angle in enumerate(joints):
            lo, hi = JOINT_LIMITS_RAD[i]
            span = hi - lo

            ratio = (angle - lo) / span if span > 0 else 0.5
            ratio = min(max(ratio, 0), 1)
            self.joint_limit_bars[i].setValue(int(ratio * 1000))
            near = ratio < 0.05 or ratio > 0.95
            if near:
                style = "QProgressBar::chunk { background-color:#ef5350; }"
            else:
                style = "QProgressBar::chunk { background-color:#66bb6a; }"

            self.joint_limit_bars[i].setStyleSheet(style)
            self.joint_limit_labels[i].setText(f"{np.degrees(angle):6.1f}°")

    # --- ACTIVATION CONTROLES ---

    def set_controls_enabled(self, enabled: bool) -> None:
        self.home_btn.setEnabled(enabled)
        self.freehand_btn.setEnabled(enabled)
        self.tcp_combo.setEnabled(enabled)
        self.mode_combo.setEnabled(enabled)
        self.tare_angles_btn.setEnabled(enabled)
        self.reset_angles_tare_btn.setEnabled(enabled)
        self._set_jog_buttons_enabled(enabled)

    def _set_jog_buttons_enabled(self, enabled: bool) -> None:
        for button in (
            self.tcp_jog_buttons + self.joint_jog_buttons + self.tcp_goto_buttons
        ):
            button.setEnabled(enabled)
