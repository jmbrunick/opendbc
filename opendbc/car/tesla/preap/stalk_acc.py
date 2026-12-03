"""No-pedal adaptive cruise by spoofing cruise-stalk presses.

Closed loop on DI_cruiseSet. The longitudinal planner already owns lead
follow and map speed, including the driver's acceleration setting. This
module only turns that accel into +/-1 and +/-5 stalk detents, or CANCEL
when regen from a lower set speed is not enough. It does not read or write
that setting.

Stock Tesla cruise cannot friction-brake. Below about 18 mph the car drops
cruise, and a down-press at that floor can crash the steering-column
module, so a down step that would land below the floor is a cancel instead.

Off unless nap_conf.stalk_acc_active. The Comma Pedal path does not call
this. Frames go out through TeslaCANPreAP.create_action_request, which
keeps the counter, CRC-8, and the driver's wiper bits.
"""

import math
import time

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons


# Planner accel is integrated over this horizon into a cruise-set target.
LOOKAHEAD_S = 1.5
# First-order smooth on that target. Snaps on the first sample.
TARGET_TAU_S = 0.45

# One press, then wait. Inside the 400-500 ms band the DI actually honors.
PRESS_GAP_MS = 450
# Ignore our own press if the bus echoes it.
ECHO_WINDOW_MS = 600
# Driver owns the stalk after a real press.
DRIVER_LOCKOUT_MS = 3000

# Display-unit floors. Tesla drops cruise here, and DN at the floor faults the SCCM.
FLOOR_MPH = 18.0
FLOOR_KPH = 29.0
# Planner accel at or below this cancels cruise (full regen) instead of stepping.
HARD_BRAKE_ACCEL = -1.2
# Missed DI reactions before we stop pressing.
MISS_LIMIT = 4

_UP = (CruiseButtons.RES_ACCEL, CruiseButtons.RES_ACCEL_2ND)
_DN = (CruiseButtons.DECEL_SET, CruiseButtons.DECEL_2ND)
_STEPS = _UP + _DN
_REAL = (
  CruiseButtons.CANCEL, CruiseButtons.MAIN,
  CruiseButtons.RES_ACCEL, CruiseButtons.RES_ACCEL_2ND,
  CruiseButtons.DECEL_SET, CruiseButtons.DECEL_2ND,
)


def gas_pause_instead_of_cancel(one_pedal_long, stalk_active) -> bool:
  """Rising gas is a long pause until a stalk pull, not a session cancel.

  Pedal cars already do this when One-Pedal Long is on. Stalk cruise does
  it whenever the mode is on, because a gas touch must not fight the spoofed
  stalk and must not end the lateral session.
  """
  return bool(one_pedal_long) or bool(stalk_active)


def _floor_ms(speed_units: str) -> float:
  if speed_units == "KPH":
    return FLOOR_KPH * CV.KPH_TO_MS
  return FLOOR_MPH * CV.MPH_TO_MS


def _steps_ms(speed_units: str) -> tuple[float, float]:
  if speed_units == "KPH":
    return CV.KPH_TO_MS, 5.0 * CV.KPH_TO_MS
  return CV.MPH_TO_MS, 5.0 * CV.MPH_TO_MS


def desired_speed_ms(v_ego, a_target, v_cruise_ms, *, lookahead_s=LOOKAHEAD_S) -> float:
  """Cruise set the planner is asking for, capped at the driver's max."""
  try:
    raw = float(v_ego) + float(a_target) * float(lookahead_s)
  except (TypeError, ValueError):
    raw = 0.0
  if not math.isfinite(raw):
    raw = 0.0
  try:
    cap = float(v_cruise_ms) if v_cruise_ms is not None else 0.0
  except (TypeError, ValueError):
    cap = 0.0
  if math.isfinite(cap) and cap > 1.0:
    raw = min(raw, cap)
  return max(0.0, raw)


class StalkAccController:
  """Decides one stalk press. carcontroller is the only TX caller."""

  def __init__(self):
    self.target_ms = None
    self._target_clock_ms = None
    self.last_tx_button = CruiseButtons.IDLE
    self.last_tx_ms = -1_000_000
    self.last_press_ms = -1_000_000
    self.lockout_until_ms = 0
    self.misses = 0
    self.fault_latched = False
    self.pending_button = None
    self.pending_set_ms = None
    self.pending_since_ms = None

  def note_tx(self, button, now_ms=None):
    """Record a stalk frame we put on the bus (ours or the engage spoofer)."""
    if now_ms is None:
      now_ms = int(time.time() * 1000)
    button = int(button)
    now_ms = int(now_ms)
    self.last_tx_button = button
    self.last_tx_ms = now_ms
    if button != CruiseButtons.IDLE:
      self.last_press_ms = now_ms

  def commit(self, button, now_ms, cruise_set_ms):
    """A press actually went out. Closed-loop accounting starts here."""
    self.note_tx(button, now_ms)
    self.pending_button = int(button)
    try:
      self.pending_set_ms = float(cruise_set_ms)
    except (TypeError, ValueError):
      self.pending_set_ms = None
    self.pending_since_ms = int(now_ms)

  def is_echo(self, button, now_ms) -> bool:
    """True when this stalk sample is our own press coming back."""
    button = int(button)
    if button == CruiseButtons.IDLE or button != self.last_tx_button:
      return False
    return (int(now_ms) - self.last_tx_ms) < ECHO_WINDOW_MS

  def note_driver(self, button, now_ms):
    """A real stalk edge. Back off so we do not fight the driver."""
    button = int(button)
    if button not in _REAL:
      return
    if self.is_echo(button, now_ms):
      return
    self.lockout_until_ms = int(now_ms) + DRIVER_LOCKOUT_MS
    self.fault_latched = False
    self.misses = 0

  def _smooth_target(self, now_ms, v_ego, a_target, v_cruise_ms):
    raw = desired_speed_ms(v_ego, a_target, v_cruise_ms)
    if self.target_ms is None or self._target_clock_ms is None:
      self.target_ms = raw
    else:
      dt = (int(now_ms) - int(self._target_clock_ms)) / 1000.0
      if dt <= 0.0:
        self.target_ms = raw
      else:
        alpha = 1.0 - math.exp(-dt / TARGET_TAU_S)
        self.target_ms = self.target_ms + alpha * (raw - self.target_ms)
    self._target_clock_ms = int(now_ms)

  def _account_pending(self, cruise_set_ms, di_state, speed_units):
    if self.pending_button is None or self.pending_since_ms is None:
      return
    if self.pending_set_ms is None or cruise_set_ms is None:
      self.pending_button = None
      return
    half, full = _steps_ms(speed_units)
    moved = float(cruise_set_ms) - float(self.pending_set_ms)
    button = self.pending_button
    followed = True
    if button in _UP:
      need = half * 0.4 if button == CruiseButtons.RES_ACCEL else full * 0.4
      followed = moved >= need
    elif button in _DN:
      need = half * 0.4 if button == CruiseButtons.DECEL_SET else full * 0.4
      followed = moved <= -need
    elif button == CruiseButtons.CANCEL:
      followed = di_state != "ENABLED"
    if followed:
      self.misses = 0
    else:
      self.misses += 1
      if self.misses >= MISS_LIMIT:
        self.fault_latched = True
    self.pending_button = None
    self.pending_set_ms = None
    self.pending_since_ms = None

  def _step_for_offset(self, offset, half, full):
    if offset <= -2.0 * full:
      return CruiseButtons.CANCEL
    if offset <= -0.6 * full:
      return CruiseButtons.DECEL_2ND
    if offset <= -0.9 * half:
      return CruiseButtons.DECEL_SET
    if offset >= full:
      return CruiseButtons.RES_ACCEL_2ND
    if offset >= half:
      return CruiseButtons.RES_ACCEL
    return None

  def _guard_floor(self, button, cruise_set_ms, speed_units):
    """DN that would pass the cruise floor becomes CANCEL (SCCM guard)."""
    if button not in _DN:
      return button
    half, full = _steps_ms(speed_units)
    step = half if button == CruiseButtons.DECEL_SET else full
    floor = _floor_ms(speed_units)
    # Already on the floor, or this detent would land below it.
    if cruise_set_ms <= floor + 0.15 or (cruise_set_ms - step) < floor - 0.05:
      return CruiseButtons.CANCEL
    return button

  def choose(self, *, now_ms, cruise_set_ms, v_ego, a_target, v_cruise_ms,
             di_state, long_active, gas_pressed, speed_units="MPH"):
    """Return the button to send, or None. Does not transmit."""
    now_ms = int(now_ms)
    di_state = di_state or "OFF"
    try:
      a_target = float(a_target)
    except (TypeError, ValueError):
      a_target = 0.0
    if not math.isfinite(a_target):
      a_target = 0.0
    try:
      v_ego = float(v_ego)
    except (TypeError, ValueError):
      v_ego = 0.0
    set_ms = None
    try:
      if cruise_set_ms is not None:
        set_ms = float(cruise_set_ms)
        if not math.isfinite(set_ms):
          set_ms = None
    except (TypeError, ValueError):
      set_ms = None

    if not long_active or gas_pressed:
      self.target_ms = None
      self._target_clock_ms = None
      return None
    if self.fault_latched or di_state != "ENABLED":
      return None
    if set_ms is None:
      return None

    gap_ok = (now_ms - self.last_press_ms) >= PRESS_GAP_MS
    if self.pending_button is not None and gap_ok:
      self._account_pending(set_ms, di_state, speed_units)
      if self.fault_latched:
        return None

    floor = _floor_ms(speed_units)
    hard = a_target <= HARD_BRAKE_ACCEL
    below = v_ego < floor - 0.3
    # Cruise cannot hold below the floor, and a hard planner brake needs
    # full regen. Both cancel even during the driver lockout.
    if below or hard:
      if not gap_ok:
        return None
      return CruiseButtons.CANCEL

    if int(now_ms) < self.lockout_until_ms:
      return None
    if not gap_ok:
      return None

    self._smooth_target(now_ms, v_ego, a_target, v_cruise_ms)
    half, full = _steps_ms(speed_units)
    offset = self.target_ms - set_ms
    button = self._step_for_offset(offset, half, full)
    if button is None:
      return None
    if a_target < -0.2 and button in _UP:
      return None
    return self._guard_floor(button, set_ms, speed_units)

  def update(self, CC, CS, tesla_can, can_bus, now_ms=None):
    """Send at most one 0x45 frame. Returns a list of CAN tuples."""
    if now_ms is None:
      now_ms = int(time.time() * 1000)
    out = getattr(CS, "out", None)
    v_ego = float(getattr(out, "vEgo", 0.0) or 0.0)
    gas = bool(getattr(out, "gasPressed", False))
    a_target = 0.0
    v_cruise = 0.0
    try:
      a_target = float(CC.actuators.accel)
    except Exception:
      a_target = 0.0
    try:
      v_cruise = float(CC.hudControl.setSpeed)
    except Exception:
      v_cruise = 0.0
    long_active = bool(getattr(CC, "longActive", False)) and bool(getattr(CS, "enableLongControl", False))
    button = self.choose(
      now_ms=now_ms,
      cruise_set_ms=getattr(CS, "di_cruise_set_ms", None),
      v_ego=v_ego,
      a_target=a_target,
      v_cruise_ms=v_cruise,
      di_state=getattr(CS, "di_cruise_state", "OFF"),
      long_active=long_active,
      gas_pressed=gas,
      speed_units=getattr(CS, "speed_units", "MPH") or "MPH",
    )
    if button is None:
      return []
    sent = self._build(CS, tesla_can, can_bus, button)
    if sent is None:
      return []
    self.commit(button, now_ms, getattr(CS, "di_cruise_set_ms", None))
    return [sent]

  def _build(self, CS, tesla_can, can_bus, button):
    msg_stw = getattr(CS, "msg_stw_actn_req", None)
    if msg_stw is None or tesla_can is None:
      return None
    counter = (int(msg_stw.get("MC_STW_ACTN_RQ", 0)) + 1) % 16
    return tesla_can.create_action_request(button, can_bus, counter, msg_stw)
