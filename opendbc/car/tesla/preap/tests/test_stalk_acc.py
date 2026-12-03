"""Stalk-cruise controller: closed loop on a simulated DI_cruiseSet."""

from pathlib import Path
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.nap_conf import resolve_long_mode
from opendbc.car.tesla.preap.stalk_acc import (
  DRIVER_LOCKOUT_MS,
  ECHO_WINDOW_MS,
  MISS_LIMIT,
  PRESS_GAP_MS,
  StalkAccController,
  gas_pause_instead_of_cancel,
)
from opendbc.car.tesla.preap.teslacan import TeslaCANPreAP
from opendbc.car.tesla.values import CANBUS, CruiseButtons


def mph(v):
  return v * CV.MPH_TO_MS


def _ctrl():
  return StalkAccController()


def _choose(ctrl, *, now_ms, cruise_mph, v_mph=None, a_target=0.0, v_cruise_mph=80.0,
            di_state="ENABLED", long_active=True, gas_pressed=False):
  if v_mph is None:
    v_mph = cruise_mph
  return ctrl.choose(
    now_ms=now_ms,
    cruise_set_ms=mph(cruise_mph),
    v_ego=mph(v_mph),
    a_target=a_target,
    v_cruise_ms=mph(v_cruise_mph),
    di_state=di_state,
    long_active=long_active,
    gas_pressed=gas_pressed,
    speed_units="MPH",
  )


def test_mode_matrix_pedal_wins_unless_forced():
  assert resolve_long_mode(False, False, False) == (False, False)
  assert resolve_long_mode(True, False, False) == (True, False)
  assert resolve_long_mode(True, True, False) == (True, False)
  assert resolve_long_mode(False, True, False) == (False, True)
  # Dev force: stalk on, pedal treated as absent.
  assert resolve_long_mode(True, False, True) == (False, True)


def test_does_not_touch_map_accel_param():
  src = Path(__file__).resolve().parents[1].joinpath("stalk_acc.py").read_text()
  assert "NAPMapSpeedAccel" not in src


def test_gas_pause_is_not_a_session_cancel():
  assert gas_pause_instead_of_cancel(False, False) is False
  assert gas_pause_instead_of_cancel(True, False) is True
  assert gas_pause_instead_of_cancel(False, True) is True


def test_one_mph_and_five_mph_steps():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=1.6) == CruiseButtons.RES_ACCEL_2ND
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=-0.5) == CruiseButtons.DECEL_SET
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=-1.0) == CruiseButtons.DECEL_2ND


def test_lead_brake_beats_a_higher_cruise_cap():
  ctrl = _ctrl()
  button = _choose(ctrl, now_ms=0, cruise_mph=60, a_target=-0.8, v_cruise_mph=80)
  assert button in (CruiseButtons.DECEL_SET, CruiseButtons.DECEL_2ND, CruiseButtons.CANCEL)


def test_tiny_offset_holds():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.05) is None


def test_presses_are_spaced_400_to_500_ms():
  assert 400 <= PRESS_GAP_MS <= 500
  ctrl = _ctrl()
  first = _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4)
  assert first == CruiseButtons.RES_ACCEL
  ctrl.commit(first, 0, mph(60))
  assert _choose(ctrl, now_ms=200, cruise_mph=60, a_target=0.4) is None
  assert _choose(ctrl, now_ms=PRESS_GAP_MS - 1, cruise_mph=60, a_target=0.4) is None
  assert _choose(ctrl, now_ms=PRESS_GAP_MS, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL


def test_dropped_press_is_retried_and_then_latches():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL
  ctrl.commit(CruiseButtons.RES_ACCEL, 0, mph(60))
  # DI never moves. Each gap is another try, until the miss latch.
  for i in range(1, MISS_LIMIT):
    now = i * PRESS_GAP_MS
    assert _choose(ctrl, now_ms=now, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL
    ctrl.commit(CruiseButtons.RES_ACCEL, now, mph(60))
    assert ctrl.misses == i
  now = MISS_LIMIT * PRESS_GAP_MS
  assert _choose(ctrl, now_ms=now, cruise_mph=60, a_target=0.4) is None
  assert ctrl.fault_latched


def test_doubled_press_does_not_send_another_up():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL
  ctrl.commit(CruiseButtons.RES_ACCEL, 0, mph(60))
  # Car applied the detent twice (60 → 62). Target was only about +1.3 mph.
  assert _choose(ctrl, now_ms=PRESS_GAP_MS, cruise_mph=62, a_target=0.4) is None
  assert ctrl.misses == 0


def test_real_stalk_press_locks_out_for_3_seconds():
  assert DRIVER_LOCKOUT_MS == 3000
  ctrl = _ctrl()
  ctrl.note_driver(CruiseButtons.RES_ACCEL, 1000)
  assert _choose(ctrl, now_ms=1000, cruise_mph=60, a_target=0.4) is None
  assert _choose(ctrl, now_ms=1000 + DRIVER_LOCKOUT_MS - 1, cruise_mph=60, a_target=0.4) is None
  assert _choose(ctrl, now_ms=1000 + DRIVER_LOCKOUT_MS, cruise_mph=60, a_target=0.4) == CruiseButtons.RES_ACCEL


def test_echo_of_our_press_is_not_a_driver_press():
  assert ECHO_WINDOW_MS >= 300
  ctrl = _ctrl()
  ctrl.commit(CruiseButtons.DECEL_SET, 5000, mph(60))
  assert ctrl.is_echo(CruiseButtons.DECEL_SET, 5200)
  assert not ctrl.is_echo(CruiseButtons.RES_ACCEL, 5200)
  assert not ctrl.is_echo(CruiseButtons.IDLE, 5200)
  assert not ctrl.is_echo(CruiseButtons.DECEL_SET, 5000 + ECHO_WINDOW_MS)
  # An echo must not start the driver lockout.
  ctrl.note_driver(CruiseButtons.DECEL_SET, 5300)
  assert ctrl.lockout_until_ms == 0


def test_floor_guard_cancels_instead_of_pressing_down():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=18, a_target=-0.8) == CruiseButtons.CANCEL
  ctrl = _ctrl()
  # 19 mph and a 5 mph detent would land at 14. That is a cancel, not DN2.
  assert _choose(ctrl, now_ms=0, cruise_mph=19, a_target=-1.0) == CruiseButtons.CANCEL


def test_hard_brake_cancels_for_regen():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=-1.3) == CruiseButtons.CANCEL
  # Hard brake still cancels during a driver lockout.
  ctrl.note_driver(CruiseButtons.RES_ACCEL, 0)
  assert _choose(ctrl, now_ms=10, cruise_mph=60, a_target=-1.5) == CruiseButtons.CANCEL


def test_below_min_cruise_speed_refuses_steps():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=30, v_mph=10, a_target=0.4, di_state="STANDBY") is None
  assert _choose(ctrl, now_ms=0, cruise_mph=30, v_mph=10, a_target=0.0, di_state="ENABLED") == CruiseButtons.CANCEL


def test_gas_touch_sends_nothing():
  ctrl = _ctrl()
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4, gas_pressed=True) is None
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=-1.5, gas_pressed=True) is None
  assert _choose(ctrl, now_ms=0, cruise_mph=60, a_target=0.4, long_active=False) is None


def test_gas_pause_holds_until_stalk_pull():
  eng = PreAPEngagement(True, 400)
  eng.cruiseEnabled = True
  eng.enableLongControl = True
  assert eng.maybe_one_pedal_gas_kick(False, True) is False
  assert eng.maybe_one_pedal_gas_kick(True, True) is True
  assert eng.enableLongControl is False
  assert eng.cruiseEnabled is True
  # Lift does not resume.
  assert eng.maybe_one_pedal_gas_kick(False, True) is False
  assert eng.enableLongControl is False
  # The on-car overlay turns double-pull off for this one resume pull.
  eng.enableDoublePull = False
  eng.process_buttons(
    CruiseButtons.MAIN, CruiseButtons.IDLE, 2000,
    mph(60), "MPH", False, False, True, False, "ENABLED", stalk_acc=True,
  )
  assert eng.enableLongControl is True


def test_brake_in_stalk_mode_drops_long_and_keeps_lateral():
  eng = PreAPEngagement(True, 400)
  eng.cruiseEnabled = True
  eng.enableLongControl = True
  eng.process_buttons(
    CruiseButtons.IDLE, CruiseButtons.IDLE, 1000,
    mph(40), "MPH", False, False, True, True, "ENABLED", stalk_acc=True,
  )
  assert eng.cruiseEnabled is True
  assert eng.enableLongControl is False


def test_send_reuses_frame_builder_and_keeps_wipers():
  packer = CANPacker("tesla_preap")
  tesla_can = TeslaCANPreAP({CANBUS.party: packer, CANBUS.autopilot_party: packer})
  msg_stw = {
    "MC_STW_ACTN_RQ": 5,
    "WprSw6Posn": 3,
    "VSL_Enbl_Rq": 1,
    "DTR_Dist_Rq": 0,
    "TurnIndLvr_Stat": 0,
  }
  ctrl = _ctrl()
  cs = SimpleNamespace(
    out=SimpleNamespace(vEgo=mph(60), gasPressed=False),
    enableLongControl=True,
    di_cruise_state="ENABLED",
    di_cruise_set_ms=mph(60),
    speed_units="MPH",
    msg_stw_actn_req=msg_stw,
  )
  cc = SimpleNamespace(
    longActive=True,
    actuators=SimpleNamespace(accel=0.4),
    hudControl=SimpleNamespace(setSpeed=mph(80)),
  )
  sends = ctrl.update(cc, cs, tesla_can, CANBUS.party, now_ms=0)
  assert len(sends) == 1
  _addr, dat, _bus = sends[0]
  assert dat[0] & 0x3F == CruiseButtons.RES_ACCEL
  assert (dat[0] >> 6) & 1 == 1
  assert dat[6] & 0x07 == 3
  assert (dat[6] >> 4) & 0x0F == 6
