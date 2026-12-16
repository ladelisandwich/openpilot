"""Mazda GEN1: openpilot's CANCEL presses on the car's own cruise-button stream (CRZ_BTNS, 0x9D), sent in step with it.

The wheel sends CRZ_BTNS every 100 ms with a 4-bit counter, and an openpilot press is one frame carrying the next counter
(mazdacan.create_button_cmd). Sent on a free-running `frame % 10` it collides with the car's own frame: in route 0000004f
segments 8-9, 249 of openpilot's 251 CANCEL frames went out less than 15 ms before a car frame carrying the same counter,
and the cruise stayed engaged through 10.7 s of presses. It dropped only at 20:10:04.008, when the car's own frame was
lost in a burst of bus errors. So a press here is sent only in the control cycle that received a car frame: it lands
about 5-15 ms after that frame, with the counter the car uses next, about 85 ms before the car's next frame.

On this car CANCEL with the cruise already off switches MAIN off (7 of 7 driver presses in the December logs, 19-60 ms
later; route 00000040 seg 48 at 19:38:05.44), which ends always-on lateral. So a CANCEL is only sent:
- while PEDALS shows the cruise engaged, with PEDALS and the car frame both current and CAN valid;
- never while the brake is pressed or within LOCKOUT of it (the brake drops the cruise by itself);
- never on top of a button the driver is pressing in that frame, and not within LOCKOUT of any car frame that carried
  one: the driver's own CANCEL drops the cruise by itself, and a PCM that takes 100 ms or more to show that on PEDALS
  would otherwise get openpilot's press in the next car frame, on a cruise already dropping (route 00000041 seg 8,
  06:34:56.020: the driver's CANCEL frame, PEDALS showed the drop 50 ms later);
- at most once per car frame, and not again within LOCKOUT of the last press. The PCM shows an accepted CANCEL on PEDALS
  10-51 ms later (driver presses, n=5) and showed openpilot's lone accepted press 130 ms later (20:10:04.008), so the
  next press is only considered once the result of the last one is visible.

Used for the presses made while openpilot emulates the radar (pcm_cruise.py, hybrid.MrccSwitch) and for
cancel_stuck_mrcc. CANCEL presses made only because openpilot is disengaged under the stock radar (CC.cruiseControl.cancel
with MRCC the master) and every RES press keep the car controller's own timing.
"""
LOCKOUT_NS = 300_000_000     # 0.3 s: after a press, and after the brake
MAX_AGE_NS = 40_000_000      # the car's CRZ_BTNS frame and PEDALS must be this recent (a lagging control loop waits)


class CruiseButtonSync:
  def __init__(self):
    self.last_press_ns: int | None = None
    self.brake_ns: int | None = None
    self.pressed_frame_ns: int | None = None   # CAN timestamp of the car frame the last press followed
    self.driver_ns: int | None = None          # the last cycle that received a car frame carrying a driver button

  def update(self, CS, now_ns: int, want_cancel: bool) -> bool:
    """Called every control cycle. True: send one CANCEL frame now, with CS.crz_btns_counter (create_button_cmd adds 1)."""
    out = CS.out
    if out.brakePressed:
      self.brake_ns = now_ns
    if CS.crz_btns_fresh and CS.crz_btns_pressed:
      self.driver_ns = now_ns
    if not want_cancel or not CS.crz_btns_fresh or CS.crz_btns_ns == self.pressed_frame_ns:
      return False
    if not out.cruiseState.enabled or out.brakePressed or not out.canValid or CS.crz_btns_pressed:
      return False
    if CS.crz_btns_age_ns > MAX_AGE_NS or CS.pedals_age_ns > MAX_AGE_NS:
      return False
    for t in (self.brake_ns, self.last_press_ns, self.driver_ns):
      if t is not None and now_ns - t < LOCKOUT_NS:
        return False
    self.last_press_ns = now_ns
    self.pressed_frame_ns = CS.crz_btns_ns
    return True
