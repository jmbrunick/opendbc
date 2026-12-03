from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla.preap import interface as preap_interface
from opendbc.car.tesla.preap.interface import (
  PREAP_FLAG_ENABLE_PEDAL,
  PREAP_FLAG_STALK_ACC,
)
from opendbc.car.tesla.values import CAR


def test_preap_interface_identifies_car_and_safety_model():
  car_params = interfaces[CAR.TESLA_MODEL_S_PREAP].get_non_essential_params(CAR.TESLA_MODEL_S_PREAP)

  assert car_params.carFingerprint == CAR.TESLA_MODEL_S_PREAP
  assert car_params.brand == "tesla"
  assert car_params.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.teslaPreap


def _params(monkeypatch, *, pedal, stalk):
  monkeypatch.setattr(preap_interface, "nap_conf", SimpleNamespace(
    use_pedal=pedal,
    radar_enabled=False,
    pedal_long_enabled=pedal,
    stalk_acc_active=stalk,
  ))
  params = structs.CarParams.new_message()
  params.wheelbase = 2.96
  return preap_interface.get_preap_params(params, fingerprint={})


def test_stock_no_pedal_is_pcm_cruise(monkeypatch):
  params = _params(monkeypatch, pedal=False, stalk=False)
  assert params.openpilotLongitudinalControl is False
  assert params.pcmCruise is True
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_STALK_ACC == 0
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_ENABLE_PEDAL == 0


def test_pedal_mode_unchanged_when_stalk_toggle_also_on(monkeypatch):
  params = _params(monkeypatch, pedal=True, stalk=False)
  assert params.openpilotLongitudinalControl is True
  assert params.pcmCruise is False
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_ENABLE_PEDAL
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_STALK_ACC == 0
  assert list(params.longitudinalTuning.kpV) == [0.0, 0.0, 0.0, 0.0]


def test_stalk_cruise_enables_op_long_without_the_pedal(monkeypatch):
  params = _params(monkeypatch, pedal=False, stalk=True)
  assert params.openpilotLongitudinalControl is True
  assert params.pcmCruise is False
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_STALK_ACC
  assert params.safetyConfigs[0].safetyParam & PREAP_FLAG_ENABLE_PEDAL == 0
  assert params.minEnableSpeed > 7.0
  assert abs(params.longitudinalActuatorDelay - 0.8) < 1e-5
