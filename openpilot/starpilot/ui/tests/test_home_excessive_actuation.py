"""Offroad_ExcessiveActuation on the StarPilot Home (LARGE, the comma 3X): the alert and its acknowledge button.

hardwared keeps the device offroad while the param exists (startup condition no_excessive_actuation) and the stock
offroad-alerts panel that offers "Acknowledge Excessive Actuation" is not part of this shell, so without this a trip
locks openpilot out for good. Offline: a throwaway params directory, no device writes."""
import copy
from dataclasses import replace
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.alertmanager import OFFROAD_ALERTS
from openpilot.starpilot.ui.home import HomeView
from openpilot.starpilot.ui.home_state import (EXCESSIVE_ACTUATION_BUTTON, EXCESSIVE_ACTUATION_NOTE, HomeAction, HomeActionKind,
                                               HomeInput, excessive_actuation_rects)
from openpilot.starpilot.ui.presentation import BitmapFonts, Profile
from openpilot.starpilot.ui.preview_home import reference_state
from openpilot.starpilot.ui.shell import ShellMode, ShellRequest
from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, RuntimeSnapshotAdapter, vehicle_ui

KEY = "Offroad_ExcessiveActuation"


def trip(params, kind="longitudinal"):
  """What selfdrived stores at a trip (alertmanager.set_offroad_alert with extra_text=str(ExcessiveActuationType))."""
  alert = copy.copy(OFFROAD_ALERTS[KEY])
  alert["extra"] = kind
  params.put(KEY, alert, block=True)


@pytest.fixture
def ui():
  with TemporaryDirectory() as directory:
    yield vehicle_ui(directory)


def home(adapter, mode=ShellMode.HOME):
  return adapter.build(mode, now_ns=NOW).home


def test_the_alert_shows_on_home_only_while_the_param_exists(ui):
  adapter = RuntimeSnapshotAdapter(ui)
  assert home(adapter).excessive_actuation == ""
  trip(ui.params)
  text = home(adapter).excessive_actuation
  assert text.startswith("Excessive longitudinal actuation detected on your last drive.") and "%1" not in text
  trip(ui.params, "lateral")
  assert home(adapter).excessive_actuation.startswith("Excessive lateral actuation")
  assert home(adapter, ShellMode.ONROAD).excessive_actuation == ""  # read for Home only
  ui.params.remove(KEY)
  assert home(adapter).excessive_actuation == ""
  ui.params.put(KEY, {"severity": 1}, block=True)  # whatever the value, the device stays offroad: still shown
  assert home(adapter).excessive_actuation


def center(rect):
  x, y, width, height = rect
  return x + width / 2, y + height / 2


@pytest.mark.parametrize("paired", (True, False))
def test_large_home_acknowledges_only_from_its_button(paired):
  actions = []
  state = replace(reference_state(), paired=paired, excessive_actuation="Excessive longitudinal actuation detected.")
  panel, button = excessive_actuation_rects(paired)
  handler = HomeInput(Profile.LARGE, actions.append)
  for start, end in ((center(panel), center(panel)),           # the text, not the button
                     (center(button), (button[0] - 5, center(button)[1])),  # released off the button
                     ((button[0] - 5, center(button)[1]), center(button))):  # pressed off the button
    handler.press(*start, 10)
    handler.release(*end, 10.1, state)
  assert actions == []
  handler.press(*center(button), 11)
  handler.release(*center(button), 11.1, state)
  assert actions == [HomeAction(HomeActionKind.ACKNOWLEDGE_EXCESSIVE_ACTUATION)]
  # no alert, no button
  actions.clear()
  handler.press(*center(button), 12)
  handler.release(*center(button), 12.1, replace(state, excessive_actuation=""))
  assert actions == []
  # the other Home targets are where they were
  handler.press(1500, 200, 13)
  handler.release(1500, 200, 13.1, state)
  if not paired:
    handler.press(1500, 350, 14)
    handler.release(1500, 350, 14.1, state)
  assert actions == [HomeAction(HomeActionKind.OPEN_TOGGLES)] + ([] if paired else [HomeAction(HomeActionKind.OPEN_PAIRING)])
  # below the pairing button, and inside the screen
  assert button[1] > panel[1] >= (295 if paired else 445) and button[1] + button[3] <= 1080


def test_compact_home_is_unchanged():
  actions = []
  state = replace(reference_state(), excessive_actuation="Excessive longitudinal actuation detected.")
  handler = HomeInput(Profile.COMPACT, actions.append)
  handler.press(200, 100, 10)
  handler.release(200, 100, 10.1, state)
  assert actions == [HomeAction(HomeActionKind.OPEN_SETTINGS)]


def drawn(state):
  view = HomeView.__new__(HomeView)
  view.fonts = Mock(spec=BitmapFonts, profile=Profile.LARGE)
  with patch.object(view, '_sidebar'), patch.object(view, '_mode_banner'), patch.object(view, '_label'), \
       patch.object(view, '_text') as text, patch.object(view, '_measure', return_value=NS(width=300, height=40)), \
       patch('openpilot.starpilot.ui.home.DriveStatsDashboard'), \
       patch('openpilot.starpilot.ui.home.rl.draw_rectangle'), \
       patch('openpilot.starpilot.ui.home.rl.draw_rectangle_rounded'), \
       patch('openpilot.starpilot.ui.home.rl.draw_rectangle_rounded_lines_ex'):
    view._large(state)
  return [call.args for call in text.call_args_list]


def test_home_draws_the_alert_its_note_and_the_button_label():
  state = replace(reference_state(), excessive_actuation="Excessive longitudinal actuation detected on your last drive.")
  calls = drawn(state)
  texts = [args[0] for args in calls]
  assert "Excessive Actuation" in texts and EXCESSIVE_ACTUATION_BUTTON in texts
  assert " ".join(texts).count("Excessive longitudinal actuation") == 1
  assert EXCESSIVE_ACTUATION_NOTE in " ".join(texts)
  _, button = excessive_actuation_rects(state.paired)
  label = next(args for args in calls if args[0] == EXCESSIVE_ACTUATION_BUTTON)
  assert button[0] <= label[3] <= button[0] + button[2] and button[1] <= label[4] <= button[1] + button[3]
  assert drawn(replace(state, excessive_actuation="")) == []


def test_acknowledging_removes_that_key_and_nothing_else(ui):
  from openpilot.starpilot.ui import runtime_app
  trip(ui.params)
  ui.params.put("DongleId", "device", block=True)
  adapter = RuntimeSnapshotAdapter(ui)
  session = runtime_app.StarShellSession.__new__(runtime_app.StarShellSession)
  session.selected = runtime_app.Destination.STAR
  session.profile = Profile.LARGE
  session._unavailable = Mock(side_effect=AssertionError("not handled"))
  shown = home(adapter)
  assert shown.excessive_actuation
  with patch.object(runtime_app.ui_state, "params", ui.params):
    handler = HomeInput(Profile.LARGE, lambda action: session._emit(ShellRequest("home", action)))
    button = center(excessive_actuation_rects(shown.paired)[1])
    handler.press(*button, 10)
    handler.release(*button, 10.1, shown)
  assert ui.params.get(KEY) is None
  assert ui.params.get("DongleId") == "device"
  assert home(adapter).excessive_actuation == ""


def test_the_device_is_held_offroad_by_exactly_this_param():
  # the startup condition the button clears (hardwared.py), and the stock widget's own action it mirrors
  from pathlib import Path
  root = Path(__file__).parents[3]
  hardwared = (root / "system/hardware/hardwared.py").read_text().splitlines()
  assert any('"no_excessive_actuation"' in line and 'params.get("Offroad_ExcessiveActuation") is None' in line for line in hardwared)
  stock = (root / "selfdrive/ui/widgets/offroad_alerts.py").read_text()
  assert 'self.params.remove("Offroad_ExcessiveActuation")' in stock
  with TemporaryDirectory() as directory:
    params = Params(directory)
    trip(params)
    assert params.get(KEY) is not None
