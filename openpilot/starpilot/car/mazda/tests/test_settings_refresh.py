"""card's and selfdrived's params threads read the AOL settings (read_settings: about 20 param files) once a second
instead of on every 100 ms pass: a changed setting is in effect at most 1 s after it was saved, never later.
"""
import tempfile
from types import SimpleNamespace
from typing import cast
from unittest.mock import patch

from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mazda.values import CAR
from opendbc.car.mazda.interface import CarInterface
from openpilot.common.params import Params
from openpilot.selfdrive.car import card as card_module
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.starpilot.aol.intent import PAUSE_LATERAL, read_settings
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent


class Clock:
  """time for the params thread: sleep advances it; the thread stops after `seconds`, and `changes` are saved on the way."""
  def __init__(self, stop_after, changes=()):
    self.now = 1000.0
    self.start = self.now
    self.stop_after = stop_after
    self.changes = dict(changes)
    self.stopped = False

  def monotonic(self):
    return self.now

  def sleep(self, seconds):
    self.now += seconds
    for at in sorted(self.changes):
      if self.now - self.start >= at:
        self.changes.pop(at)()
    self.stopped = self.now - self.start >= self.stop_after


def run(obj, module, clock):
  stop = SimpleNamespace(is_set=lambda: clock.stopped)
  reads = []

  def counting(params):
    reads.append(clock.now)
    return read_settings(params)
  with patch.object(module, 'time', SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep, monotonic_ns=lambda: int(clock.now * 1e9))), \
       patch.object(module, 'read_settings', side_effect=counting):
    obj.params_thread(stop)
  return reads


def card_for(params):
  cp = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
  card = Car.__new__(Car)
  card.params, card.CP = params, cp
  card.CI = cast(CarInterfaceBase, SimpleNamespace(CP=cp, CC=None))
  card.slc_transport_available = False
  card.v_cruise_helper = VCruiseHelper(cp)
  card.aol_card_intent = MazdaStockCardIntent(cp, read_settings(params))
  return card


def selfdrived_for(params):
  sd = SelfdriveD.__new__(SelfdriveD)
  sd.params, sd.aol_replay, sd.mazda_hooks = params, True, None
  sd.refresh_saved_driving_mode = lambda now_ns: None
  return sd


def test_settings_read_once_a_second_and_a_change_applies_within_one():
  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    params.put_bool('AlwaysOnLateral', True, block=True)
    params.put('LKASButtonControl', 0, block=True)
    for make, module, settings in ((card_for, card_module, lambda obj: obj.aol_card_intent.settings),
                                   (selfdrived_for, selfdrived_module, lambda obj: obj.aol_settings)):
      obj = make(params)
      saved: list[float] = []
      clock = Clock(5.0)
      clock.changes[2.25] = lambda saved=saved, clock=clock: (saved.append(clock.now),
                                                              params.put('LKASButtonControl', PAUSE_LATERAL, block=True))
      reads = run(obj, module, clock)
      # 5 s of a 100 ms loop: 5 reads (the first one at once), not 50
      assert len(reads) == 5, (module.__name__, reads)
      assert reads[0] == clock.start
      assert all(abs((later - earlier) - 1.0) < 1e-6 for earlier, later in zip(reads, reads[1:], strict=False))
      # the change saved at 2.3 s is read at 3.0 s
      assert settings(obj).lkas_action == PAUSE_LATERAL
      assert 0 < min(at for at in reads if at >= saved[0]) - saved[0] <= 1.0
      params.put('LKASButtonControl', 0, block=True)


def test_each_new_params_thread_reads_at_once():
  # Dom's tests call params_thread again after saving a setting and expect it read: a new thread reads on its first pass
  with tempfile.TemporaryDirectory() as directory:
    params = Params(directory)
    params.put_bool('AlwaysOnLateral', True, block=True)
    for make, module in ((card_for, card_module), (selfdrived_for, selfdrived_module)):
      obj = make(params)
      for _ in range(3):
        assert len(run(obj, module, Clock(0.1))) == 1
