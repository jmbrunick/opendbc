import numpy as np

from opendbc.car import get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.nap_conf import conf_pedal_long, conf_stalk_acc, nap_conf

# Safety param flags matching tesla_preap.h (renumbered — LONG_CONTROL removed as dead code)
PREAP_FLAG_ENABLE_PEDAL = 1
PREAP_FLAG_RADAR_EMULATION = 2
PREAP_FLAG_STALK_ACC = 1 << 7
from opendbc.car.tesla.preap.constants import (
  ACCEL_PREAP_BP, ACCEL_PREAP_PROFILES,
  PEDAL_LONG_K_BP, PEDAL_LONG_KP_V, PEDAL_LONG_KI_V,
)

try:
  from openpilot.common.params import Params as _Params
  _params = _Params()
except ImportError:
  _params = None


def get_preap_accel_limits(current_speed):
  personality = 1
  if _params is not None:
    try:
      personality = int(_params.get("LongitudinalPersonality", return_default=True))
    except (TypeError, ValueError):
      pass
  profile = ACCEL_PREAP_PROFILES.get(personality, ACCEL_PREAP_PROFILES[1])
  a_max = float(np.interp(current_speed, ACCEL_PREAP_BP, profile))
  return -1.5, a_max


def get_preap_params(ret, fingerprint):
  # Build safety param flags for the standalone Pre-AP safety mode
  flags = 0
  # pedal_long / stalk_acc honor NAPStalkAccForce. A test double that only
  # sets use_pedal keeps today's pedal path (conf_* falls back to it).
  use_pedal = conf_pedal_long(nap_conf)
  stalk_acc = conf_stalk_acc(nap_conf)
  radar_enabled = nap_conf.radar_enabled
  carlog.info("Pre-AP fingerprint: use_pedal=%s stalk_acc=%s radar_enabled=%s",
              use_pedal, stalk_acc, radar_enabled)

  if use_pedal:
    flags |= PREAP_FLAG_ENABLE_PEDAL
  if stalk_acc:
    flags |= PREAP_FLAG_STALK_ACC
  if radar_enabled:
    flags |= PREAP_FLAG_RADAR_EMULATION

  ret.safetyConfigs = [
    get_safety_config(structs.CarParams.SafetyModel.teslaPreap, int(flags)),
  ]
  ret.radarUnavailable = not radar_enabled
  ret.steerControlType = structs.CarParams.SteerControlType.angle
  # Pedal: openpilot actuates throttle. Stalk cruise (no pedal, toggle on):
  # openpilot's planner runs and the stalk spoofer tracks it. Otherwise
  # stock Tesla CC holds speed and op-long would only discard the plan.
  if use_pedal or stalk_acc:
    ret.openpilotLongitudinalControl = True
    ret.pcmCruise = False
  else:
    ret.openpilotLongitudinalControl = False
    ret.pcmCruise = True

  if stalk_acc and not use_pedal:
    # Feedforward is the planner accel (PID gains stay 0). The stalk loop
    # is slower than the pedal, so the actuator delay is longer.
    ret.longitudinalTuning.kpBP = [0.0]
    ret.longitudinalTuning.kpV = [0.0]
    ret.longitudinalTuning.kiBP = [0.0]
    ret.longitudinalTuning.kiV = [0.0]
    try:
      ret.longitudinalTuning.kf = 1.0
    except AttributeError:
      pass
    ret.longitudinalActuatorDelay = 0.8
    ret.minEnableSpeed = 18.0 * CV.MPH_TO_MS

  if use_pedal:
    ret.longitudinalTuning.kpBP = PEDAL_LONG_K_BP
    ret.longitudinalTuning.kpV = PEDAL_LONG_KP_V
    ret.longitudinalTuning.kiBP = PEDAL_LONG_K_BP
    ret.longitudinalTuning.kiV = PEDAL_LONG_KI_V
    # kf=1.0 feedforward: a_target passes through 1:1 to pedal mapping
    try:
      ret.longitudinalTuning.kf = 1.0
    except AttributeError:
      pass  # kf not available in all capnp schema versions
    ret.longitudinalActuatorDelay = 0.4

  # Legacy Model S steering and physical params
  ret.steerLimitTimer = 0.4
  ret.steerActuatorDelay = 0.1
  ret.steerAtStandstill = True
  ret.alphaLongitudinalAvailable = False
  ret.vEgoStopping = 0.1
  ret.vEgoStarting = 0.1
  ret.stoppingDecelRate = 1.0

  # Pre-AP Model S is physically the same platform as HW1/HW2/HW3 Model S.
  # Vehicle params (mass=2100, wheelbase=2.960, steerRatio=15.0) come from
  # CarSpecs in values.py — do NOT override them here to avoid double-counting
  # STD_CARGO_KG (the framework adds it automatically).
  # Confirmed by Lukas (xnor-tech): identical to HW3.
  ret.centerToFront = ret.wheelbase * 0.5

  return ret
