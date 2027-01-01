"""Regression tests for saving an edited resource when it is deselected."""
from types import SimpleNamespace

import pytest

pytest.importorskip("OpenGL")
try:
    import PyQt6  # noqa: F401
except ImportError:
    pytest.importorskip("PyQt5")

from klampt.apps import klampt_browser as browser
from klampt.io import loader


@pytest.mark.parametrize("modified, accept", [(True, True), (True, False), (False, False)])
def test_remove_config(tmp_path, monkeypatch, modified, accept):
    original = [0.0, 0.0, 0.0]
    edited = [1.0, 2.0, 3.0]
    fn = str(tmp_path / "edited.config")
    loader.save(original, "Config", fn)
    item = browser.ResourceItem(edited)
    state = SimpleNamespace(active={fn: item},
                            modified={fn} if modified else set(),
                            visCache=[])
    buttons = browser.QtWidgets.QMessageBox
    if browser.PYQT_VERSION > 5:
        answer = buttons.StandardButton.Yes if accept else buttons.StandardButton.No
    else:
        answer = buttons.Yes if accept else buttons.No
    calls = []

    def question(*args):
        calls.append(args)
        return answer

    monkeypatch.setattr(buttons, "question", question)
    browser.ResourceBrowser.remove(state, fn)

    assert loader.load("Config", fn) == (edited if modified and accept else original)
    assert len(calls) == int(modified)
    assert fn not in state.active
    assert state.visCache == [(fn, item)]
    if modified and accept:
        assert fn not in state.modified


def test_remove_trajectory(tmp_path, monkeypatch):
    from klampt.model.trajectory import Trajectory

    fn = str(tmp_path / "edited.path")
    Trajectory([0.0, 1.0], [[0.0], [1.0]]).save(fn)
    edited = Trajectory([0.0, 2.0], [[3.0], [4.0]])
    item = browser.ResourceItem(edited)
    state = SimpleNamespace(active={fn: item}, modified={fn}, visCache=[])
    buttons = browser.QtWidgets.QMessageBox
    answer = buttons.StandardButton.Yes if browser.PYQT_VERSION > 5 else buttons.Yes
    monkeypatch.setattr(buttons, "question", lambda *args: answer)

    browser.ResourceBrowser.remove(state, fn)

    result = loader.load("Trajectory", fn)
    assert result.times == edited.times
    assert result.milestones == edited.milestones
    assert fn not in state.modified
    assert fn not in state.active
    assert state.visCache == [(fn, item)]
