# calibration_dialog.py
from ..compensation import CalibrationSettings
from ..qt_signal import Signal
from PyQt6.QtWidgets import QButtonGroup
from PyQt6.QtWidgets import QDialog
from PyQt6.QtWidgets import QDialogButtonBox
from PyQt6.QtWidgets import QDoubleSpinBox
from PyQt6.QtWidgets import QGridLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QHBoxLayout
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QRadioButton
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from numpy.typing import ArrayLike
import numpy as np


class CalibrationParametersDialog(QDialog):
    settings_applied = Signal(object)  # émet un CalibrationSettings

    LABELS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
    UNITS = ("N", "N", "N", "N·m", "N·m", "N·m")

    _settings: CalibrationSettings
    _cog: np.ndarray | None  # (3,), repère loadcell
    _R: np.ndarray  # (3, 3), loadcell -> base
    offset_spins: list[QDoubleSpinBox]
    cog_label: QLabel
    rb_loadcell: QRadioButton
    rb_cog: QRadioButton
    rb_custom: QRadioButton
    group: QButtonGroup
    custom_spins: list[QDoubleSpinBox]

    def __init__(
        self,
        settings: CalibrationSettings,
        cog: ArrayLike | None = None,
        R_base_from_lc: ArrayLike | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Paramètres de calibration - Loadcell")
        self.setModal(True)
        self.setMinimumWidth(380)

        self._settings = settings
        self._cog = None if cog is None else np.asarray(cog, float)
        self._R = (
            np.eye(3) if R_base_from_lc is None else np.asarray(R_base_from_lc, float)
        )

        root = QVBoxLayout(self)
        root.addWidget(self._build_offsets_group())
        root.addWidget(self._build_cog_group())
        root.addWidget(self._build_reference_group())

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok
            | QDialogButtonBox.StandardButton.Apply
            | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self._on_ok)
        buttons.rejected.connect(self.reject)
        apply_button = buttons.button(QDialogButtonBox.StandardButton.Apply)
        assert apply_button is not None  # demandé dans les boutons ci-dessus
        apply_button.clicked.connect(self._on_apply)
        root.addWidget(buttons)

        self._load_from_settings(settings)

    # ---------- construction de l'UI ----------
    def _build_offsets_group(self) -> QGroupBox:
        box = QGroupBox("Décalages manuels (ajoutés aux valeurs affichées)")
        grid = QGridLayout(box)
        self.offset_spins = []
        for i, (lab, unit) in enumerate(zip(self.LABELS, self.UNITS)):
            spin = QDoubleSpinBox()
            spin.setRange(-1e4, 1e4)
            spin.setDecimals(4)
            spin.setSingleStep(0.01)
            spin.setSuffix(f" {unit}")
            self.offset_spins.append(spin)
            row, col = i % 3, (i // 3) * 2
            grid.addWidget(QLabel(lab), row, col)
            grid.addWidget(spin, row, col + 1)
        reset = QPushButton("Remettre à zéro")
        reset.clicked.connect(lambda: [s.setValue(0.0) for s in self.offset_spins])
        grid.addWidget(reset, 3, 0, 1, 4)
        return box

    def _build_cog_group(self) -> QGroupBox:
        box = QGroupBox(
            "Centre de masse identifié (axes de la base, X -> droite Y -> l'avant Z -> haut )"
        )
        lay = QHBoxLayout(box)
        self.cog_label = QLabel()
        lay.addWidget(self.cog_label)
        self._refresh_cog_label()
        return box

    def _build_reference_group(self) -> QGroupBox:
        box = QGroupBox("Exprimer les forces et moments au point :")
        lay = QVBoxLayout(box)

        self.rb_loadcell = QRadioButton("Origine de la loadcell")
        self.rb_cog = QRadioButton("Centre de masse mesuré")
        self.rb_custom = QRadioButton(
            "Point personnalisé (x, y, z en axes de la base, depuis l'origine loadcell)"
        )
        self.group = QButtonGroup(self)
        for rb in (self.rb_loadcell, self.rb_cog, self.rb_custom):
            self.group.addButton(rb)
            lay.addWidget(rb)

        row = QHBoxLayout()
        self.custom_spins = []
        for axis in "xyz":
            row.addWidget(QLabel(axis))
            spin = QDoubleSpinBox()
            spin.setRange(-10.0, 10.0)
            spin.setDecimals(5)
            spin.setSingleStep(0.001)
            spin.setSuffix(" m")
            self.custom_spins.append(spin)
            row.addWidget(spin)
        lay.addLayout(row)

        self.rb_custom.toggled.connect(self._update_enabled)
        self.rb_cog.toggled.connect(self._update_enabled)
        return box

    # ---------- logique ----------
    def _refresh_cog_label(self) -> None:
        if self._cog is None:
            self.cog_label.setText("Non identifié")
        else:
            x, y, z = self._R @ self._cog  # loadcell -> axes de la base
            self.cog_label.setText(f"x = {x:.5f} m    y = {y:.5f} m    z = {z:.5f} m")

    def _update_enabled(self) -> None:
        for s in self.custom_spins:
            s.setEnabled(self.rb_custom.isChecked())
        # le CoG n'est sélectionnable que s'il existe
        self.rb_cog.setEnabled(self._cog is not None)

    def _load_from_settings(self, st: CalibrationSettings) -> None:
        for spin, v in zip(self.offset_spins, st.offsets):
            spin.setValue(float(v))
        for spin, v in zip(self.custom_spins, st.custom_point):
            spin.setValue(float(v))
        mode = st.ref_mode
        {"loadcell": self.rb_loadcell, "cog": self.rb_cog, "custom": self.rb_custom}[
            mode
        ].setChecked(True)
        self._update_enabled()

    def get_settings(self) -> CalibrationSettings:
        if self.rb_cog.isChecked():
            mode = "cog"
        elif self.rb_custom.isChecked():
            mode = "custom"
        else:
            mode = "loadcell"
        return CalibrationSettings(
            offsets=np.array([s.value() for s in self.offset_spins]),
            ref_mode=mode,
            custom_point=np.array([s.value() for s in self.custom_spins]),
        )

    def _on_apply(self) -> None:
        self.settings_applied.emit(self.get_settings())

    def _on_ok(self) -> None:
        self._on_apply()
        self.accept()
