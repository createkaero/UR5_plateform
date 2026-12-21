"""Threads de communication RTDE avec le UR5."""

from .robot_state import RobotState
from PyQt6.QtCore import QThread
from PyQt6.QtCore import pyqtSignal
import rtde_control
import rtde_receive
import time

# --- THREAD DE CONNEXION RTDE CONTROL ---


class ConnectWorker(QThread):
    connected_ok = pyqtSignal(object)
    connection_failed = pyqtSignal(str)
    connection_lost = pyqtSignal(str)

    def __init__(self, robot_ip, lock, parent=None):
        super().__init__(parent)
        self.robot_ip = robot_ip
        self.lock = lock
        self.is_running = False
        self.rtde_c = None

    def run(self):
        self.is_running = True
        try:
            self.rtde_c = rtde_control.RTDEControlInterface(
                self.robot_ip, frequency=125
            )
            self.rtde_c.setWatchdog(min_frequency=1.0)
            self.rtde_c.setTcp([0, 0, 0, 0, 0, 0])
        except Exception as e:  # noqa: BLE001 - erreur ur_rtde de type quelconque : signalée, le thread s'arrête
            self.connection_failed.emit(str(e))
            return

        self.connected_ok.emit(self.rtde_c)

        while self.is_running:
            try:
                with self.lock:
                    self.rtde_c.kickWatchdog()
            except Exception as e:  # noqa: BLE001 - erreur ur_rtde de type quelconque : signalée, le thread s'arrête
                self.connection_lost.emit(str(e))
                break
            self.msleep(100)

    def stop(self):
        self.is_running = False
        self.wait()


# --- THREAD DE LECTURE RTDE ---


class RTDEReceiveWorker(QThread):
    """Publie l'état du robot une fois par nouveau paquet RTDE.

    Les get*() de ur_rtde renvoient le dernier paquet reçu sans attendre :
    la boucle se cale donc sur l'horodatage contrôleur (getTimestamp) et ne
    publie que lorsqu'il change, soit au plus 500 fois par seconde sur un
    UR5e. Entre deux paquets, time.sleep libère le GIL pour les autres
    threads (GUI, loadcell).

    Publication : `latest` (RobotState immuable, None avant le premier
    paquet), lu à la demande par les autres threads (affichage, loadcell,
    séquences). Aucun signal par paquet : seuls les événements rares
    (connexion perdue ou refusée) passent par des signaux.
    """

    connection_failed = pyqtSignal(str)
    connection_lost = pyqtSignal(str)
    # connected_ok = pyqtSignal(object)

    IDLE_SLEEP_S = 0.001  # < 2 ms, la période RTDE à 500 Hz

    def __init__(self, robot_ip, parent=None):
        super().__init__(parent)
        self.robot_ip = robot_ip
        self.running = False
        self.rtde_r = None
        self.latest = None  # RobotState, remplacé à chaque nouveau paquet

    def run(self):
        try:
            self.rtde_r = rtde_receive.RTDEReceiveInterface(
                self.robot_ip, frequency=500
            )
            self.running = True

        except Exception as e:  # noqa: BLE001 - erreur ur_rtde de type quelconque : signalée, le thread s'arrête
            self.connection_failed.emit(str(e))
            return

        last_timestamp = None
        while self.running:
            try:
                if not self.rtde_r.isConnected():
                    raise ConnectionError("Connexion perdue avec le robot.")
                timestamp = self.rtde_r.getTimestamp()
                if timestamp == last_timestamp:
                    time.sleep(self.IDLE_SLEEP_S)
                    continue
                last_timestamp = timestamp
                pose = self.rtde_r.getActualTCPPose()
                joints = self.rtde_r.getActualQ()
                speed = self.rtde_r.getActualTCPSpeed()
                self.latest = RobotState.now(pose, joints, speed)

            except Exception as e:  # noqa: BLE001 - erreur ur_rtde de type quelconque : signalée, le thread s'arrête
                print("CONNEXION PERDUE .....................")
                print(e)
                self.connection_lost.emit(str(e))
                self.running = False
                break

    def stop(self):
        self.running = False
        self.wait()


# --- THREAD POUR LES COMMANDES ROBOT ---


class ActionWorker(QThread):
    finished_ok = pyqtSignal()
    failed = pyqtSignal(str)

    def __init__(self, fn, rtde_c, lock, wait_async=False, parent=None):
        super().__init__(parent)
        self.fn, self.rtde_c, self.lock, self.wait_async = fn, rtde_c, lock, wait_async

    def run(self):
        try:
            with self.lock:
                self.fn()  # retourne tout de suite si asynchronous=True
            if self.wait_async:
                while True:
                    with self.lock:
                        progress = self.rtde_c.getAsyncOperationProgress()
                    if progress < 0:  # plus d'opération en cours
                        break
                    self.msleep(20)
        except Exception as e:  # noqa: BLE001 - erreur ur_rtde de type quelconque : signalée, le thread s'arrête
            self.failed.emit(str(e))
            return
        self.finished_ok.emit()
