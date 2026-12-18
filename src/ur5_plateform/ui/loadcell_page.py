"""Page Loadcell."""

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import QCheckBox
from PyQt6.QtWidgets import QComboBox
from PyQt6.QtWidgets import QFileDialog
from PyQt6.QtWidgets import QGridLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QHBoxLayout
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QLineEdit
from PyQt6.QtWidgets import QMessageBox
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from ..config import CHANNELS
from ..config import LOADCELL_HOST_DEFAULT
from ..config import LOADCELL_PORT_DEFAULT
from ..loadcell_processing import FirstOrderLowPass
from ..loadcell_processing import TrailHistory
from ..loadcell_processing import WRENCH_CHANNELS
import pyqtgraph as pg

# --- PAGE LOAD CELL ---


class LoadcellPage(QWidget):
    connect_requested = pyqtSignal(str, int)
    record_toggled = pyqtSignal(bool, str)
    refresh_requested = pyqtSignal(float, int, int)
    tare_requested = pyqtSignal()
    tangage_requested = pyqtSignal()
    roulis_requested = pyqtSignal()
    Yaw_requested = pyqtSignal()
    calibration_request = pyqtSignal()
    calibration_parameters_requested = pyqtSignal()
    on_high_frequency_changed = pyqtSignal(bool)

    CHANNELS = list(WRENCH_CHANNELS)
    UNITS = ["N", "N", "N", "Nm", "Nm", "Nm"]
    COLORS = ["#e53935", "#43a047", "#1e88e5", "#fb8c00", "#8e24aa", "#00897b"]
    TRAIL_LENGTH = 500
    speed = 0.1
    FILTER_CUTOFF_HZ = 5.0
    FILTER_ENABLED = True

    def __init__(self, parent=None):
        super().__init__(parent)

        # filtre passe-bas (affichage seulement)
        self.display_filter = FirstOrderLowPass(self.FILTER_CUTOFF_HZ, len(self.CHANNELS))

        self.trail = TrailHistory(self.CHANNELS, self.TRAIL_LENGTH)
        root = QHBoxLayout(self)

        # --- PANNEAU GAUCHE ---
        left = QVBoxLayout()
        left_widget = QWidget()
        left_widget.setLayout(left)
        left_widget.setMaximumWidth(340)
        self.host_input = QLineEdit(LOADCELL_HOST_DEFAULT)
        self.port_input = QLineEdit(str(LOADCELL_PORT_DEFAULT))
        self.connect_btn = QPushButton("Log in")
        self.connect_btn.clicked.connect(
            lambda: self.connect_requested.emit(
                self.host_input.text().strip(), int(self.port_input.text().strip() or 0)
            )
        )
        left.addWidget(self.connect_btn)
        # self.conn_status_label = QLabel("Disconnect")
        # form.addRow(self.conn_status_label)
        # left.addWidget(box)

        # --- LECTURE LIVE ---
        box = QGroupBox("Live data")
        grid = QGridLayout(box)
        self.reading_labels = {}
        self.channel_checkboxes = {}

        for i, (channel, unit, color) in enumerate(
            zip(self.CHANNELS, self.UNITS, self.COLORS)
        ):
            # Case à cocher à gauche (colonne 0), avec le nom du canal
            cb = QCheckBox(channel)
            cb.setChecked(True)
            cb.setStyleSheet(f"QCheckBox {{ color: {color}; font-weight: bold; }}")
            cb.toggled.connect(
                lambda checked, ch=channel: self._on_channel_toggled(ch, checked)
            )
            grid.addWidget(cb, i, 0)
            self.channel_checkboxes[channel] = cb

            # Valeur (colonne 1) et unité (colonne 2)
            label = QLabel("—")
            label.setFont(QFont("Monospace", 12))
            grid.addWidget(label, i, 1)
            grid.addWidget(QLabel(unit), i, 2)

            self.reading_labels[channel] = label

        left.addWidget(box)

        # --- GRAVITÉ + FILTRE ---
        options_layout = QHBoxLayout()
        self.frequency_checkbox = QCheckBox("High Hz measurement")
        self.frequency_checkbox.setChecked(False)
        self.frequency_checkbox.toggled.connect(self.on_high_frequency_changed.emit)
        options_layout.addWidget(self.frequency_checkbox)
        self.filter_checkbox = QCheckBox("Low-pass filter")
        self.filter_checkbox.setChecked(self.FILTER_ENABLED)
        self.filter_checkbox.toggled.connect(self._on_filter_toggled)
        options_layout.addWidget(self.filter_checkbox)
        left.addLayout(options_layout)

        self.tare_btn = QPushButton("Inertia mesure")
        self.tare_btn.clicked.connect(self.tare_requested.emit)
        self.take_calibration = QPushButton("Calibration")
        self.take_calibration.clicked.connect(self.calibration_request.emit)
        self.calibration_parameters = QPushButton("Calibration parameters")
        self.calibration_parameters.clicked.connect(
            self.calibration_parameters_requested.emit
        )
        self.tangage_btn = QPushButton("Pitch mesure")
        self.tangage_btn.clicked.connect(self.tangage_requested.emit)
        self.roulis_btn = QPushButton("Roll Mesure")
        self.roulis_btn.clicked.connect(self.roulis_requested.emit)
        self.Yaw_btn = QPushButton("Yaw Mesure")
        self.Yaw_btn.clicked.connect(self.Yaw_requested.emit)
        left.addWidget(self.take_calibration)
        left.addWidget(self.calibration_parameters)
        left.addWidget(self.tare_btn)
        left.addWidget(self.tangage_btn)
        left.addWidget(self.roulis_btn)
        left.addWidget(self.Yaw_btn)
        self.tare_btn.setEnabled(False)
        self.tangage_btn.setEnabled(False)
        self.roulis_btn.setEnabled(False)
        self.Yaw_btn.setEnabled(False)

        # --- SWEEP STEP ---
        step = QGroupBox("Sweep parameter")
        step_layout = QHBoxLayout(step)

        # Step
        step_group = QVBoxLayout()
        step_group.addWidget(QLabel("Step (°) :"))

        self.step_combo = QComboBox()
        self.step_combo.addItems(["0.5", "1", "2", "5", "10"])
        self.step_combo.setCurrentIndex(1)
        step_group.addWidget(self.step_combo)

        step_layout.addLayout(step_group)

        # Départ
        start_group = QVBoxLayout()
        start_group.addWidget(QLabel("Start (°) :"))

        self.start_combo = QComboBox()
        self.start_combo.addItems([str(i) for i in range(-20, 20)])
        self.start_combo.setCurrentIndex(0)
        start_group.addWidget(self.start_combo)

        step_layout.addLayout(start_group)

        # Fin
        stop_group = QVBoxLayout()
        stop_group.addWidget(QLabel("End (°) :"))

        self.stop_combo = QComboBox()
        self.stop_combo.addItems([str(i) for i in range(-19, 21)])
        self.stop_combo.setCurrentIndex(39)
        stop_group.addWidget(self.stop_combo)

        step_layout.addLayout(stop_group)

        # Bouton Appliquer
        button = QPushButton("Apply")
        button.clicked.connect(self._on_apply_step)
        step_layout.addWidget(button)

        left.addWidget(step)

        # --- ENREGISTREMENT ---
        box = QGroupBox("Save CSV")
        record_layout = QVBoxLayout(box)
        self.record_btn = QPushButton("Choose a file and start")
        self.record_btn.setCheckable(True)
        self.record_btn.clicked.connect(self._on_record_toggled)
        record_layout.addWidget(self.record_btn)
        self.record_status_label = QLabel("Not saved")
        self.record_status_label.setWordWrap(True)
        record_layout.addWidget(self.record_status_label)
        left.addWidget(box)
        left.addStretch()
        root.addWidget(left_widget)

        # --- GRAPHE ---
        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setLabel("bottom", "Sample")
        self.plot_widget.setLabel("left", "Value")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.addLegend()
        self.curves = {}

        for channel, color in zip(self.CHANNELS, self.COLORS):
            self.curves[channel] = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color=color, width=2), name=channel
            )

        root.addWidget(self.plot_widget, stretch=1)
        self.set_connected(False)
        self.showMaximized()

    def _on_filter_toggled(self, checked):
        self.FILTER_ENABLED = checked
        # Réinitialise l'état du filtre pour éviter un saut à la réactivation
        self.display_filter.reset()

    def _on_channel_toggled(self, channel, checked):
        self.curves[channel].setVisible(checked)

    def _set_channels(self, channels_to_show):
        """Coche uniquement les canaux donnés, décoche les autres."""
        for channel, cb in self.channel_checkboxes.items():
            cb.setChecked(channel in channels_to_show)

    def _on_apply_step(self):
        STEP = float(self.step_combo.currentText().split()[0])
        START = int(self.start_combo.currentText().split()[0])
        STOP = int(self.stop_combo.currentText().split()[0])
        if START >= STOP:
            QMessageBox.critical(
                self,
                "Erreur Paramètre",
                f"La valeur de départ est plus grand ou égale à la valeur de fin",
            )
        else:
            self.refresh_requested.emit(STEP, START, STOP)

    def _on_record_toggled(self, checked):
        if checked:
            path, _ = QFileDialog.getSaveFileName(
                self, "Enregistrer sous", "loadcell.csv", "CSV (*.csv)"
            )

            if not path:
                self.record_btn.setChecked(False)
                return

            self.record_btn.setText("Arrêter l'enregistrement")
            self.record_status_label.setText(f"Enregistrement en cours")
            self.record_toggled.emit(True, path)

        else:
            self.record_btn.setText("Choisir un fichier et démarrer")
            self.record_status_label.setText("Non enregistré")
            self.record_toggled.emit(False, "")

    def set_connected(self, connected):
        self.connect_btn.setEnabled(not connected)
        self.record_btn.setEnabled(connected)
        self.take_calibration.setEnabled(connected)
        # self.conn_status_label.setText("Connecté" if connected else "Disconnected")
        # self.conn_status_label.setStyleSheet(
        #    "color:#66bb6a;font-weight:bold;" if connected else "color:#ef5350;"
        # )

    def set_connecting(self, connecting):
        self.connect_btn.setEnabled(not connecting)

    def calibration_done(self, finish):
        self.tare_btn.setEnabled(finish)
        self.tangage_btn.setEnabled(finish)
        self.roulis_btn.setEnabled(finish)
        self.Yaw_btn.setEnabled(finish)
        self.take_calibration.setEnabled(not finish)

    def update_reading(self, reading):

        # FILTRE PASSE-BAS
        if self.FILTER_ENABLED:
            reading = self.low_pass_filter(reading)

        # AFFICHAGE LIVE
        for channel, value in zip(self.CHANNELS, reading):
            self.reading_labels[channel].setText(f"{value:.3f}")

        # HISTORIQUE / GRAPHE
        self.trail.append(reading)
        for channel in self.CHANNELS:
            self.curves[channel].setData(self.trail.x, self.trail.series[channel])

    def low_pass_filter(self, reading):
        """
        Filtre passe-bas IIR du 1er ordre.
        reading : liste/tuple [Fx, Fy, Fz, Mx, My, Mz]
        retourne : liste filtrée
        """
        # Fréquence d'échantillonnage supposée
        hz = 400 if self.frequency_checkbox.isChecked() else 100
        return self.display_filter(reading, hz)
