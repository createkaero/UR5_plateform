"""Page Loadcell."""

from ..config import LOADCELL_HOST_DEFAULT
from ..config import LOADCELL_PORT_DEFAULT
from ..config import LOADCELL_SAMPLE_RATE_HZ
from ..loadcell_processing import BatchLowPass
from ..loadcell_processing import SampleRing
from ..loadcell_processing import WRENCH_CHANNELS
from ..loadcell_processing import block_mean
from ..qt_signal import Signal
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
from collections.abc import Container
import numpy as np
import pyqtgraph as pg

# --- PAGE LOAD CELL ---


class LoadcellPage(QWidget):
    connect_requested = Signal(str, int)
    record_toggled = Signal(bool, str)
    refresh_requested = Signal(float, int, int)
    tare_requested = Signal()
    tangage_requested = Signal()
    roulis_requested = Signal()
    Yaw_requested = Signal()
    calibration_request = Signal()
    calibration_parameters_requested = Signal()

    CHANNELS = WRENCH_CHANNELS
    UNITS = ("N", "N", "N", "Nm", "Nm", "Nm")
    COLORS = ("#e53935", "#43a047", "#1e88e5", "#fb8c00", "#8e24aa", "#00897b")
    PLOT_WINDOW_S = 10  # durée affichée par le graphe défilant
    DOWNSAMPLE_SAMPLES_PER_PX = 1.0  # cible du sous-échantillonnage auto (filtre coupé)
    # Filtre actif : points tracés par courbe sur la fenêtre, chacun la moyenne
    # de MEAN_BLOCK échantillons (20 ms) ; 10 points par période à 5 Hz
    FILTERED_POINTS = 500
    MEAN_BLOCK = PLOT_WINDOW_S * LOADCELL_SAMPLE_RATE_HZ // FILTERED_POINTS
    FILTER_CUTOFF_HZ = 5.0
    FILTER_ENABLED_AT_START = True  # état initial de la case « Low-pass filter »

    filter_enabled: bool  # suit la case à cocher
    display_filter: BatchLowPass
    history: SampleRing
    host_input: QLineEdit
    port_input: QLineEdit
    connect_btn: QPushButton
    reading_labels: dict[str, QLabel]
    channel_checkboxes: dict[str, QCheckBox]
    filter_checkbox: QCheckBox
    tare_btn: QPushButton
    take_calibration: QPushButton
    calibration_parameters: QPushButton
    tangage_btn: QPushButton
    roulis_btn: QPushButton
    Yaw_btn: QPushButton
    step_combo: QComboBox
    start_combo: QComboBox
    stop_combo: QComboBox
    record_btn: QPushButton
    record_status_label: QLabel
    robot_warning_label: QLabel
    plot_widget: pg.PlotWidget
    curves: dict[str, pg.PlotDataItem]

    def __init__(self, parent: QWidget | None = None) -> None:
        # Stubs PyQt6 6.12 : parent annoté typing.Self au lieu de QWidget | None
        super().__init__(parent)  # pyrefly: ignore[bad-argument-type]
        self.filter_enabled = self.FILTER_ENABLED_AT_START

        # Passe-bas (affichage seulement), appliqué à chaque échantillon à la
        # vraie cadence du capteur
        self.display_filter = BatchLowPass(
            self.FILTER_CUTOFF_HZ, LOADCELL_SAMPLE_RATE_HZ
        )
        self.history = SampleRing(
            self.PLOT_WINDOW_S * LOADCELL_SAMPLE_RATE_HZ, len(self.CHANNELS)
        )
        root = QHBoxLayout(self)

        # --- PANNEAU GAUCHE ---
        left = QVBoxLayout()
        left_widget = QWidget()
        left_widget.setLayout(left)
        left_widget.setMaximumWidth(340)
        self.robot_warning_label = QLabel(
            "⚠ Aucune donnée du robot : la pose est à zéro dans le CSV "
            "et la compensation de gravité est fausse."
        )
        self.robot_warning_label.setWordWrap(True)
        self.robot_warning_label.setStyleSheet(
            "background:#fff3e0; color:#e65100; border:1px solid #ffb74d;"
            "border-radius:4px; padding:6px; font-weight:bold;"
        )
        self.robot_warning_label.setVisible(False)
        left.addWidget(self.robot_warning_label)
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
        self.filter_checkbox.setChecked(self.filter_enabled)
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
        # Axe x fixe (temps relatif au dernier échantillon) : pyqtgraph ne
        # reconstruit pas l'axe et la grille verticale à chaque
        # rafraîchissement, comme il le fait quand l'axe défile (~15 %)
        plot_item = self.plot_widget.getPlotItem()
        assert plot_item is not None  # créé par PlotWidget.__init__
        plot_item.getViewBox().setXRange(
            -self.PLOT_WINDOW_S, 0, padding=0
        )  # coupe aussi l'autorange en x
        self.plot_widget.setMouseEnabled(x=False, y=True)
        self.plot_widget.setLabel("left", "Value")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.addLegend()
        self.curves = {}

        for channel, color in zip(self.CHANNELS, self.COLORS):
            curve = self.plot_widget.plot([], [], name=channel)
            # Après plot() : PlotItem.addItem impose ses propres réglages de
            # sous-échantillonnage à chaque courbe ajoutée.
            # Par défaut pyqtgraph vise ~5 échantillons par pixel, donc rien
            # n'est réduit pour 10 000 échantillons sur ~1500 px. Ici ~1 bloc
            # par pixel, tracé par son min et son max (pics conservés). Pas de
            # setter pour ce facteur dans pyqtgraph 0.14. Sans effet sur les
            # 500 points du mode filtré (moins d'un point par pixel).
            curve.opts["autoDownsampleFactor"] = self.DOWNSAMPLE_SAMPLES_PER_PX
            curve.setDownsampling(auto=True, method="peak")
            curve.setClipToView(True)
            self.curves[channel] = curve
        self._apply_curve_style()

        root.addWidget(self.plot_widget, stretch=1)
        self.set_connected(False)
        self.showMaximized()

    def _on_filter_toggled(self, checked: bool) -> None:
        self.filter_enabled = checked
        # Réinitialise l'état du filtre pour éviter un saut à la réactivation
        self.display_filter.reset()
        self._apply_curve_style()

    def _apply_curve_style(self) -> None:
        """Trait selon le mode d'affichage (6 courbes x 10 s, budget 40 ms).

        Filtre actif : 500 moyennes par courbe en trait de 2 px sans
        anticrénelage (~8 ms par rafraîchissement). Filtre coupé : tous les
        échantillons (pics visibles) en trait de 1 px anticrénelé (~10 ms) ;
        en 2 px, le moteur raster de Qt y met 60 à 150 ms. Un trait de 2 px
        anticrénelé coûte ~55 ms même avec 500 points.
        """
        filtered = self.filter_enabled
        for channel, color in zip(self.CHANNELS, self.COLORS):
            curve = self.curves[channel]
            curve.opts["antialias"] = not filtered  # appliqué par setPen
            curve.setPen(pg.mkPen(color=color, width=2 if filtered else 1))

    def _on_channel_toggled(self, channel: str, checked: bool) -> None:
        self.curves[channel].setVisible(checked)

    def _set_channels(self, channels_to_show: Container[str]) -> None:
        """Coche uniquement les canaux donnés, décoche les autres."""
        for channel, cb in self.channel_checkboxes.items():
            cb.setChecked(channel in channels_to_show)

    def _on_apply_step(self) -> None:
        STEP = float(self.step_combo.currentText().split()[0])
        START = int(self.start_combo.currentText().split()[0])
        STOP = int(self.stop_combo.currentText().split()[0])
        if START >= STOP:
            QMessageBox.critical(
                self,
                "Erreur Paramètre",
                "La valeur de départ est plus grand ou égale à la valeur de fin",
            )
        else:
            self.refresh_requested.emit(STEP, START, STOP)

    def _on_record_toggled(self, checked: bool) -> None:
        if checked:
            path, _ = QFileDialog.getSaveFileName(
                self, "Enregistrer sous", "loadcell.csv", "CSV (*.csv)"
            )

            if not path:
                self.record_btn.setChecked(False)
                return

            self.record_btn.setText("Arrêter l'enregistrement")
            self.record_status_label.setText("Enregistrement en cours")
            self.record_toggled.emit(True, path)

        else:
            self.record_btn.setText("Choisir un fichier et démarrer")
            self.record_status_label.setText("Non enregistré")
            self.record_toggled.emit(False, "")

    def set_robot_data_missing(self, missing: bool) -> None:
        """Avertit quand la loadcell mesure sans pose du robot à jour."""
        if self.robot_warning_label.isHidden() == missing:  # seulement si ça change
            self.robot_warning_label.setVisible(missing)

    def set_connected(self, connected: bool) -> None:
        self.connect_btn.setEnabled(not connected)
        self.record_btn.setEnabled(connected)
        self.take_calibration.setEnabled(connected)
        # self.conn_status_label.setText("Connecté" if connected else "Disconnected")
        # self.conn_status_label.setStyleSheet(
        #    "color:#66bb6a;font-weight:bold;" if connected else "color:#ef5350;"
        # )

    def set_connecting(self, connecting: bool) -> None:
        self.connect_btn.setEnabled(not connecting)

    def calibration_done(self, finish: bool) -> None:
        self.tare_btn.setEnabled(finish)
        self.tangage_btn.setEnabled(finish)
        self.roulis_btn.setEnabled(finish)
        self.Yaw_btn.setEnabled(finish)
        self.take_calibration.setEnabled(not finish)

    def update_samples(
        self, t: np.ndarray, wrench: np.ndarray, draw: bool = True, plot: bool = True
    ) -> None:
        """Ajoute un lot d'échantillons : t (n,) en s, wrench (n, 6).

        Le filtre et l'historique avancent toujours. Si draw (page visible),
        les libellés montrent le dernier échantillon du lot, et le graphe est
        redessiné si plot aussi. Filtre actif, le graphe trace des moyennes de
        MEAN_BLOCK échantillons (anti-repliement en plus du passe-bas du 1er
        ordre, qui laisse encore ~20 % à 25 Hz). L'axe x est le temps relatif
        au dernier échantillon, fixe de -PLOT_WINDOW_S à 0.
        """
        if self.filter_enabled:
            wrench = self.display_filter(wrench)
        self.history.extend(t, wrench)
        if not draw:
            return
        for channel, value in zip(self.CHANNELS, wrench[-1]):
            self.reading_labels[channel].setText(f"{value:.3f}")
        if not plot:
            return
        times, values = self.history.view()
        latest = times[-1]
        if self.filter_enabled:
            times, values = block_mean(
                times, values, self.MEAN_BLOCK, self.history.total - self.history.count
            )
        times = times - latest
        for i, channel in enumerate(self.CHANNELS):
            self.curves[channel].setData(times, values[:, i])

    def clear_history(self) -> None:
        """Nouvelle connexion : le temps capteur repart de 0."""
        self.history.clear()
        self.display_filter.reset()
        for curve in self.curves.values():
            curve.setData([], [])
