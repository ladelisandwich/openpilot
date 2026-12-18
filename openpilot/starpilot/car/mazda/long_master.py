"""controlsd's speed controller while the Mazda hybrid's stock radar (MRCC) drives.

With hybrid longitudinal the car's ACC master is either the stock radar (MRCC, the driver's standard mode) or
openpilot's emulated radar (Experimental). While MRCC drives, openpilot stays engaged with CC.longActive true (the
hybrid arbiter needs it to take over at once when the driver chooses Experimental) but nothing it computes is sent, so
LongControl integrated aTarget - aEgo for minutes with no effect: carControl accel -3.0 to -3.5 m/s^2 with aTarget near
0 (4f--6 20:05-20:07, 52--10/11 12:33-12:35). A takeover then started from that integral: 4f--6 20:07:00.46, a distance+
long press at 70 mph, braked at about -2 m/s^2 for 8 s to 39 mph with no lead (the hybrid's 1.5 s blend from the stock
radar's command ends in the wound output).

The car controller says each cycle whether its ACC master follows openpilot's accel: carOutput.actuatorsOutput
.longControlState is off while it does not (MRCC master, a takeover still silencing the radar, an undo, the emulated
radar's keepalive/standby frames; opendbc mazda carcontroller). controlsd resets LongControl's PID on such a cycle, as
it does when CC.longActive is false. CC.longActive, LongControl's own state and everything sent are unchanged; carOutput
lags one card cycle (10 ms), so a takeover starts from the stock radar's last command (the existing blend) into aTarget
with a fresh integral. An unseen carOutput never resets (today's behaviour). Built once in Controls.__init__: None for
every car but the hybrid (param 0, a Torque Interceptor car without hybrid longitudinal, every other brand).
"""
from opendbc.car.structs import car

from openpilot.starpilot.car.mazda.hybrid_buttons import mazda_hybrid_buttons_active

OFF = car.CarControl.Actuators.LongControlState.off


class LongMaster:
  @staticmethod
  def not_applied(sm) -> bool:
    """The latest carOutput says the car's ACC master did not follow openpilot's accel."""
    return bool(sm.seen['carOutput'] and sm['carOutput'].actuatorsOutput.longControlState == OFF)


def make_long_master(CP) -> LongMaster | None:
  return LongMaster() if mazda_hybrid_buttons_active(CP) else None
