"""card.py's Mazda call sites (starpilot/car/mazda/card_hooks.py), driven through card's own methods: the hooks object
is built only for a Mazda, and each of its four call sites does what the helper's own tests expect (test_ti_startup.py,
test_low_set_speed.py, test_card_hooks.py), so a Dom merge that moves or drops one fails here instead of on the road.

  - ti_startup_pending and inactive_keepalive: Car.step with a faked state_update, built like Dom's test_init_lifecycle
    Bolt case, once with a Mock hooks object (the call sites alone) and once with the real hooks reading fake CAN parsers
  - owns_set_speed (Lower Minimum Set Speed) and update_buttons (the hybrid mode button): a real Car for a CX-9 with
    TI, radar emulation and hybrid long, through Car.state_update and Car.state_publish, like Dom's test_radar_deferral
"""
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, PropertyMock, patch

from opendbc.car import Bus, frozen_params, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car import card as card_module
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS
from openpilot.starpilot.car.mazda.card_hooks import MazdaCard, make_card_hooks
from openpilot.starpilot.vehicle_startup import VehicleStartupOwner

TI_RE = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.RADAR_EMULATION)
TI_RE_HYBRID = TI_RE | int(MazdaSafetyFlags.HYBRID_LONG)


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)
    self.put = []

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put.append((key, value))


def cx9(flags=TI_RE_HYBRID):
  return structs.CarParams(brand='mazda', carFingerprint='MAZDA_CX9_2021', flags=flags, openpilotLongitudinalControl=True,
                           pcmCruise=True)


class SubMaster:
  def __init__(self):
    self.valid = {'carControl': False}
    self.alive = {'carControl': True}
    self.seen = {'onroadEvents': True, 'carControl': True}
    self.logMonoTime = {'carControl': time.monotonic_ns()}
    self.recv_time = {'carControl': time.monotonic()}

  def __getitem__(self, key):
    return [] if key == 'onroadEvents' else structs.CarControl().as_reader()

  def all_alive(self, services):
    return all(self.alive[name] for name in services)


class TestFactory(unittest.TestCase):
  def test_only_a_mazda_gets_hooks(self):
    self.assertIsInstance(make_card_hooks(cx9(), FakeParams()), MazdaCard)
    self.assertIsNone(make_card_hooks(structs.CarParams(brand='toyota'), FakeParams()))
    self.assertIsNone(Car.mazda_hooks)  # cards built without __init__ (Dom's tests) see no hooks

  def test_delegation(self):
    hooks = make_card_hooks(cx9(), FakeParams(LowerMinSetSpeed=True, ExperimentalMode=False))
    emulating = SimpleNamespace(CC=SimpleNamespace(hybrid_radar=SimpleNamespace(emulating=True)))
    mrcc = SimpleNamespace(CC=SimpleNamespace(hybrid_radar=SimpleNamespace(emulating=False)))
    self.assertTrue(hooks.owns_set_speed(emulating))
    self.assertFalse(hooks.owns_set_speed(mrcc))
    # radar emulation always keeps the car bus fed while carControl is invalid
    cs = SimpleNamespace(canValid=True, canTimeout=False)
    self.assertTrue(hooks.inactive_keepalive(SimpleNamespace(can_parsers={}), cs))
    self.assertFalse(hooks.ti_startup_pending(SimpleNamespace(can_parsers={}), cs))  # CarState valid: nothing pending


def bare_card(test, cp, hooks, ci, params):
  """A Car without __init__, as Dom's test_init_lifecycle builds one, with state_update faked."""
  card = Car.__new__(Car)
  card.CP = cp
  card.vehicle_startup = VehicleStartupOwner()
  card.ci_initialized = False
  card.initialized_prev = False
  card.aol_replay = False
  card.ioniq6_long_prearmed = False
  card.ioniq6_long_selected = False
  card.can_callbacks = (lambda wait_for_one=False: [], lambda frames: None)
  card.mazda_hooks = hooks
  test.sent = []
  test.enterContext(patch.object(card, 'CI', ci, create=True))
  test.enterContext(patch.object(card, 'params', params, create=True))
  test.enterContext(patch.object(card, 'pm', SimpleNamespace(send=lambda service, packet: test.sent.append(packet)), create=True))
  test.sm = SubMaster()
  test.enterContext(patch.object(card, 'sm', test.sm, create=True))
  card.state_publish = Mock()

  def state_update(*, defer_radar=False):
    card._deferred_radar_can = []
    return test.cs, None
  card.state_update = Mock(side_effect=state_update)
  card.RI = SimpleNamespace(update=Mock(return_value=None))
  card._deferred_radar_can = []
  return card


class TestCardCallSites(unittest.TestCase):
  """The two readiness call sites with a Mock hooks object: card asks the hooks and acts on their answer."""
  def make_card(self, cp, hooks):
    self.ci = SimpleNamespace(CS=SimpleNamespace(), CC=SimpleNamespace(), init=Mock(),
                              apply=Mock(return_value=(object(), [CanData(0x243, b'\x00' * 8, 0)])))
    self.cs = SimpleNamespace(canValid=False, canTimeout=False)
    return bare_card(self, cp, hooks, self.ci, FakeParams())

  def test_ti_startup_lets_card_initialize_on_the_car_bus(self):
    hooks = Mock(spec=MazdaCard)
    hooks.ti_startup_pending.return_value = False
    card = self.make_card(cx9(), hooks)
    card.step()
    hooks.ti_startup_pending.assert_called_with(self.ci, self.cs)
    self.ci.init.assert_not_called()  # CAN invalid and no TI startup: stock output stays intact

    hooks.ti_startup_pending.return_value = True
    card.step()
    self.ci.init.assert_called_once()

  def test_inactive_keepalive_sends_on_invalid_carcontrol(self):
    hooks = Mock(spec=MazdaCard)
    hooks.ti_startup_pending.return_value = True
    card = self.make_card(cx9(), hooks)
    card.step()
    self.ci.init.assert_called_once()
    applied = self.ci.apply.call_count
    hooks.inactive_keepalive.return_value = True
    card.step()
    hooks.inactive_keepalive.assert_called_with(self.ci, self.cs)
    self.assertEqual(self.ci.apply.call_count, applied + 1)
    hooks.inactive_keepalive.return_value = False
    card.step()
    self.assertEqual(self.ci.apply.call_count, applied + 1)

  def test_other_brands_never_read_can_parsers(self):
    # the readiness rule must not touch CI.can_parsers for a car without hooks (Dom's fake CIs have none)
    card = self.make_card(structs.CarParams(brand='toyota'), None)
    card.step()
    self.ci.init.assert_not_called()


class _State:
  counter_fail = 0

  def valid(self, current_nanos, bus_timeout):
    return True


def _parser(bus_timeout=False):
  return SimpleNamespace(bus_timeout=bus_timeout, _last_update_nanos=1, message_states={0: _State()})


class TestCardTiStartupRealHooks(unittest.TestCase):
  """The same call sites with the real hooks (ti_startup.py) and fake CAN parsers: card initializes on the car bus
  alone while only the interceptor's bus is silent, and sends inactive frames on a live but invalid carControl."""
  def make_card(self, flags):
    cp = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
    cp.flags = flags
    self.order = []

    def apply(cc, _now):
      self.order.append(('apply', cc.enabled, cc.latActive, cc.longActive))
      return object(), [CanData(0x243, b'\x00' * 8, 0)]

    self.ci = SimpleNamespace(CS=SimpleNamespace(), CC=SimpleNamespace(),
                              can_parsers={Bus.pt: _parser(), Bus.body: _parser(bus_timeout=True), Bus.cam: _parser()},
                              init=Mock(side_effect=lambda *_: self.order.append('init')), apply=Mock(side_effect=apply))
    self.cs = SimpleNamespace(canValid=False, canTimeout=True)  # bus 1 silent: CarState invalid
    params = SimpleNamespace(put_bool=lambda k, v: self.order.append((k, v)))
    return bare_card(self, cp, make_card_hooks(cp, FakeParams()), self.ci, params)

  def test_ti_startup_initializes_on_the_car_bus_alone(self):
    card = self.make_card(TI_RE)
    card.step()
    self.assertEqual(self.order[:2], ['init', ('ControlsReady', True)])
    self.ci.init.assert_called_once()

  def test_mazda_without_the_interceptor_waits_for_valid_can(self):
    card = self.make_card(int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.RADAR_EMULATION))
    for _ in range(3):
      card.step()
    self.ci.init.assert_not_called()
    self.assertTrue(all(not messaging.log_from_bytes(p).valid for p in self.sent))

  def test_radar_emulation_sends_inactive_frames_on_invalid_carcontrol(self):
    card = self.make_card(TI_RE)
    card.step()  # initializes (above)
    self.ci.apply.reset_mock()
    self.order.clear()
    sent_before = len(self.sent)
    card.step()  # carControl alive, still invalid
    self.assertEqual(self.order, [('apply', False, False, False)])
    self.assertEqual(len(self.sent), sent_before + 1)
    self.assertFalse(messaging.log_from_bytes(self.sent[-1]).valid)
    self.sm.alive['carControl'] = False
    card.step()  # no live controller: nothing
    self.assertEqual(self.ci.apply.call_count, 1)


class TestCardRealCar(unittest.TestCase):
  """A real Car for this car's configuration (params under a throwaway prefix), CarInterface.update faked."""
  def make_card(self, *, flags=TI_RE_HYBRID, low_set_speed=True):
    self.enterContext(OpenpilotPrefix())
    self.params = Params()
    self.params.put_bool('LowerMinSetSpeed', low_set_speed, block=True)
    self.params.put_bool('ExperimentalMode', False, block=True)
    cp = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
    cp.flags = flags
    cp.openpilotLongitudinalControl = True
    self.ci = CarInterface(cp)
    card = Car(CI=self.ci, RI=RadarInterfaceBase(cp))
    # what card's first step does (opendbc/car/frozen_params.py): from here on nothing may write its CarParams
    self.assertFalse(frozen_params.frozen(card.CP))
    card_module.guard_car_params(card)
    self.assertTrue(frozen_params.frozen(card.CP))
    self.addCleanup(lambda: self.assertTrue(frozen_params.unchanged(card.CP), 'CarParams written after card froze it'))
    self.cs = structs.CarState(canValid=True, vEgo=5.0)
    self.enterContext(patch.object(card_module.messaging, 'drain_sock_raw', Mock(return_value=[b'frames'])))
    self.enterContext(patch.object(card_module, 'can_capnp_to_list', Mock(return_value=[(1, [])])))
    self.enterContext(patch.object(self.ci, 'update', Mock(side_effect=lambda _: self.cs)))
    self.enterContext(patch.object(card.sm, 'update', Mock()))
    self.published = []
    self.enterContext(patch.object(card.pm, 'send', lambda service, message: self.published.append(service)))
    self.written = []  # card's own Params, which it handed to the hooks; Params writes are asynchronous
    self.enterContext(patch.object(card.params, 'put_bool', side_effect=lambda key, value, block=False:
                                   self.written.append((key, value))))
    return card

  def emulating(self, value):
    return patch.object(type(self.ci.CC.hybrid_radar), 'emulating', new_callable=PropertyMock, return_value=value)

  def test_card_builds_the_hooks_for_this_car(self):
    card = self.make_card()
    self.assertIsInstance(card.mazda_hooks, MazdaCard)

  def test_lower_min_set_speed_owns_the_set_speed_only_while_emulating(self):
    card = self.make_card()
    seen = []
    update_cruise_speed = card.update_cruise_speed

    def spy(*args, **kwargs):
      seen.append(card.v_cruise_helper.owner_set_speed)  # decided before the cruise helper runs this frame
      return update_cruise_speed(*args, **kwargs)
    self.enterContext(patch.object(card, 'update_cruise_speed', spy))
    for emulating in (True, False, True):
      with self.emulating(emulating):
        card.state_update()
    self.assertEqual(seen, [True, False, True])

  def test_lower_min_set_speed_toggle_off(self):
    card = self.make_card(low_set_speed=False)
    with self.emulating(True):
      card.state_update()
    self.assertFalse(card.v_cruise_helper.owner_set_speed)

  def press(self, card, frames, *, invalid_frames=0):
    for i in range(frames + 1):
      self.ci.CS.distance_increase_button = int(i < frames)
      card.state_publish(structs.CarState(canValid=i >= invalid_frames), None)

  def test_hybrid_button_long_press_switches_the_acc_master(self):
    card = self.make_card()
    self.press(card, CRUISE_LONG_PRESS)
    self.assertEqual(self.written, [('ExperimentalMode', True)])
    self.assertIn('carState', self.published)

  def test_hybrid_button_ignores_a_press_while_can_is_invalid(self):
    card = self.make_card()
    self.press(card, CRUISE_LONG_PRESS, invalid_frames=CRUISE_LONG_PRESS // 2)  # what is left is a short tap in MRCC
    self.assertEqual(self.written, [])

  def test_no_hybrid_button_without_hybrid_long(self):
    card = self.make_card(flags=TI_RE)
    self.press(card, CRUISE_LONG_PRESS)
    self.assertEqual(self.written, [])


if __name__ == '__main__':
  unittest.main()
