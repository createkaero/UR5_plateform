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
from ..config import LOADCELL_SAMPLE_RATE_HZ
from ..loadcell_processing import BatchLowPass
from ..loadcell_processing import SampleRing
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

    CHANNELS = list(WRENCH_CHANNELS)
    UNITS = ["N", "N", "N", "Nm", "Nm", "Nm"]
    COLORS = ["#e53935", "#43a047", "#1e88e5", "#fb8c00", "#8e24aa", "#00897b"]
    PLOT_WINDOW_S = 10  # durée affichée par le graphe défilant
    speed = 0.1
    FILTER_CUTOFF_HZ = 5.0
    FILTER_ENABLED = True

    def __init__(self, parent=None):
        super().__init__(parent)

        # Passe-bas (affichage seulement), appliqué à chaque échantillon à la
        # vraie cadence du capteur
        self.display_filter = BatchLowPass(self.FILTER_CUTOFF_HZ, LOADCELL_SAMPLE_RATE_HZ)
        self.history = SampleRing(self.PLOT_WINDOW_S * LOADCELL_SAMPLE_RATE_HZ, len(self.CHANNELS))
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
        self.plot_widget.setLabel("bottom", "Time (s)")
        self.plot_widget.setLabel("left", "Value")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.addLegend()
        self.curves = {}

        for channel, color in zip(self.CHANNELS, self.COLORS):
            # Trait de 1 px : en 2 px, le moteur raster de Qt met ~10x plus de
            # temps à dessiner (~56 ms par rafraîchissement pour 6 x 10 s, plus
            # que les 40 ms du timer ; ~5 ms en 1 px)
            curve = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color=color, width=1), name=channel
            )
            # ~1 point par pixel, pics conservés : 10 000 échantillons par courbe
            curve.setDownsampling(auto=True, method="peak")
            curve.setClipToView(True)
            self.curves[channel] = curve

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

    def update_samples(self, t, wrench, draw=True):
        """Ajoute un lot d'échantillons : t (n,) en s, wrench (n, 6).

        Le filtre et l'historique avancent toujours ; le graphe n'est
        redessiné que si draw (page visible). Les libellés montrent le
        dernier échantillon du lot.
        """
        if self.FILTER_ENABLED:
            wrench = self.display_filter(wrench)
        self.history.extend(t, wrench)
        if not draw:
            return
        for channel, value in zip(self.CHANNELS, wrench[-1]):
            self.reading_labels[channel].setText(f"{value:.3f}")
        times, values = self.history.view()
        for i, channel in enumerate(self.CHANNELS):
            self.curves[channel].setData(times, values[:, i])

    def clear_history(self):
        """Nouvelle connexion : le temps capteur repart de 0."""
        self.history.clear()
        self.display_filter.reset()
        for curve in self.curves.values():
            curve.setData([], [])
