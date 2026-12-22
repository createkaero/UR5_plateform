"""MainWindow : navigation par onglets entre les pages."""

from collections.abc import Iterator
from ur5_plateform.ui.main_window import MainWindow
import pytest


@pytest.fixture
def win(qapp) -> Iterator[MainWindow]:
    w = MainWindow()
    w.ui_timer.stop()
    w.health_timer.stop()
    yield w
    w.deleteLater()


def enabled_tabs(win: MainWindow) -> list[str]:
    return [
        win.tabs.tabText(i) for i in range(win.tabs.count()) if win.tabs.isTabEnabled(i)
    ]


def test_one_tab_per_page_starting_on_connexion(win) -> None:
    assert [win.tabs.tabText(i) for i in range(win.tabs.count())] == list(win.PAGES)
    assert win.tabs.currentWidget() is win.connection_page
    assert win.header.title_label.text() == "Connexion"


def test_go_to_page_selects_its_tab_and_title(win) -> None:
    win._set_robot_ui_locked(False)

    win._go_to_page("Loadcell")

    assert win.tabs.currentWidget() is win.loadcell_page
    assert win.header.title_label.text() == "Loadcell"


def test_clicking_a_tab_updates_the_title(win) -> None:
    win._set_robot_ui_locked(False)

    win.tabs.setCurrentIndex(win.PAGES.index("Trajectory"))  # comme un clic

    assert win.tabs.currentWidget() is win.suivi_trajectoire
    assert win.header.title_label.text() == "Trajectory"


def test_only_connexion_is_reachable_while_locked(win) -> None:
    win._set_robot_ui_locked(True)
    assert enabled_tabs(win) == ["Connexion"]

    win._set_robot_ui_locked(False)
    assert enabled_tabs(win) == list(win.PAGES)
