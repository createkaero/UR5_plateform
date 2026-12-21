"""Signal(...) : pyqtSignal(...) accepté par le vérificateur de types.

Les stubs de PyQt6 6.12 déclarent l'argument `arguments` de pyqtSignal sans
valeur par défaut, alors qu'il est facultatif : chaque `pyqtSignal(str)` est
signalé comme un appel incomplet. Signal crée exactement le même objet ; PyQt
enregistre toute instance de pyqtSignal trouvée dans le corps d'une classe,
quel que soit l'endroit où elle a été créée.
"""

from PyQt6.QtCore import pyqtSignal


def Signal(*types: object) -> pyqtSignal:
    return pyqtSignal(*types)  # pyrefly: ignore[missing-argument]
