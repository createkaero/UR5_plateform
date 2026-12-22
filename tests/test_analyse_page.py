"""PageAnalyse : un seul calcul à la fois, lancé seulement avec un fichier choisi."""

from collections.abc import Iterator
from ur5_plateform.ui.analyse_page import PageAnalyse
import pytest


@pytest.fixture
def page(qapp) -> Iterator[PageAnalyse]:
    p = PageAnalyse()
    yield p
    p.deleteLater()


def analysis_buttons(page: PageAnalyse) -> dict[str, bool]:
    return {
        "inertie": page.bouton_inertie.isEnabled(),
        "aero": page.bouton_aero.isEnabled(),
        "loadcell": page.bouton_loadcell.isEnabled(),
    }


def test_no_analysis_without_a_file(page) -> None:
    assert analysis_buttons(page) == {
        "inertie": False,
        "aero": False,
        "loadcell": False,
    }


def test_all_analyses_available_once_a_file_is_chosen(page) -> None:
    page.champ_fichier.setText("mesures.csv")
    page.maj_etat_boutons()

    assert analysis_buttons(page) == {"inertie": True, "aero": True, "loadcell": True}


def test_no_second_analysis_while_one_runs(page, monkeypatch) -> None:
    from ur5_plateform.ui import analyse_page

    started: list[str] = []
    monkeypatch.setattr(
        analyse_page.AnalyseThread, "start", lambda self: started.append(self.nom)
    )
    monkeypatch.setattr(analyse_page.Path, "is_file", lambda self: True)
    page.champ_fichier.setText("mesures.csv")
    page.maj_etat_boutons()

    page.bouton_inertie.click()  # calcul en cours (thread non démarré ici)

    assert started == ["Analyse d'inertie"]
    assert analysis_buttons(page) == {
        "inertie": False,
        "aero": False,
        "loadcell": False,
    }
