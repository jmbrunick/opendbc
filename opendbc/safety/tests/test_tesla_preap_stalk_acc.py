#!/usr/bin/env python3
"""tesla_preap stalk-ACC flag. Stock 0x45 behavior stays when the flag is off."""

import unittest

import crcmod

from opendbc.can import CANPacker
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety

PREAP_FLAG_STALK_ACC = 1 << 7
STALK_IDLE = 0
STALK_CANCEL = 1
STALK_MAIN = 2
STALK_UP2 = 4
STALK_DN2 = 8
STALK_UP1 = 16
STALK_DN1 = 32

_STW_CRC = crcmod.mkCrcFun(0x11D, initCrc=0x00, rev=False, xorOut=0xFF)


def _stw_crc(data: bytes) -> int:
  return _STW_CRC(data[:7]) & 0xFF


class TestTeslaPreAPStalkAcc(unittest.TestCase):
  # Not a second safety mode. The cross-car TX scan skips classes with no list.
  TX_MSGS = None

  def setUp(self):
    self.packer = CANPackerSafety("tesla_preap")
    self.py_packer = CANPacker("tesla_preap")
    self.safety = libsafety_py.libsafety
    self._init(PREAP_FLAG_STALK_ACC)

  def _init(self, flags):
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaPreap, flags)
    self.safety.init_tests()

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _rx(self, msg):
    return self.safety.safety_rx_hook(msg)

  def _stw(self, lever, counter=1, vsl=1, crc=True):
    values = {
      "SpdCtrlLvr_Stat": lever,
      "VSL_Enbl_Rq": vsl,
      "MC_STW_ACTN_RQ": counter,
      "CRC_STW_ACTN_RQ": 0,
    }
    addr, data, bus = self.py_packer.make_can_msg("STW_ACTN_RQ", 0, values)
    data = bytearray(data)
    if crc:
      data[7] = _stw_crc(data)
    return libsafety_py.make_CANPacket(addr, bus, bytes(data))

  def _rx_stalk(self, counter):
    # Real stalk sample. Panda stores its counter; our TX must be counter+1.
    self._rx(self._stw(STALK_IDLE, counter=counter))

  def _cruise(self, set_speed, kph=False):
    self._rx(self.packer.make_can_msg_safety("DI_state", 0, {
      "DI_cruiseSet": set_speed,
      "DI_speedUnits": 1 if kph else 0,
      "DI_cruiseState": 2,
    }))

  def _speed_mph(self, mph):
    self._rx(self.packer.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleSpeed": mph * 1.609344}))

  def _engage(self):
    self._rx(self.packer.make_can_msg_safety("DI_torque2", 0, {"DI_gear": 4}))
    self._rx(self._stw(STALK_MAIN, counter=0))
    self.safety.set_timer(700000)
    self.assertTrue(self.safety.get_controls_allowed())

  def _ready(self, *, cruise=60.0, mph=60.0, counter=3):
    self._engage()
    self._cruise(cruise)
    self._speed_mph(mph)
    self._rx_stalk(counter)
    self.safety.set_timer(1_000_000)

  def test_flag_off_allows_stock_levers_without_crc(self):
    self._init(0)
    self.safety.set_controls_allowed(True)
    for lever in (STALK_IDLE, STALK_CANCEL, STALK_MAIN, STALK_UP1, STALK_UP2, STALK_DN1, STALK_DN2, 7):
      raw = self.packer.make_can_msg_safety("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": lever})
      self.assertTrue(self._tx(raw), lever)
    # CANCEL while disallowed still clears the PCM latch, and is still sent.
    self.safety.set_controls_allowed(False)
    self._rx(self.packer.make_can_msg_safety("DI_torque2", 0, {"DI_gear": 4}))
    self._rx(self.packer.make_can_msg_safety("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": STALK_MAIN}))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_timer(700000)
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": STALK_CANCEL})))

  def test_main_and_unknown_levers_blocked(self):
    self._ready()
    self.assertFalse(self._tx(self._stw(STALK_MAIN, counter=4)))
    self.assertFalse(self._tx(self._stw(7, counter=4)))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_steps_need_controls_counter_crc_and_vsl(self):
    self._ready(counter=3)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4, crc=False)))
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4, vsl=0)))
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=9)))
    self.assertTrue(self._tx(self._stw(STALK_UP1, counter=4)))

  def test_rate_limit_300_ms(self):
    self._ready(counter=3)
    self.safety.set_timer(2_000_000)
    self.assertTrue(self._tx(self._stw(STALK_DN1, counter=4)))
    self.safety.set_timer(2_000_000 + 299_000)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4)))
    self.safety.set_timer(2_000_000 + 300_000)
    self.assertTrue(self._tx(self._stw(STALK_UP1, counter=4)))

  def test_no_up_while_gas_pressed_dn_still_allowed(self):
    self._ready(counter=3)
    self._rx(self.packer.make_can_msg_safety("DI_torque1", 0, {"DI_pedalPos": 20}))
    self.safety.set_timer(3_000_000)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4)))
    self.assertFalse(self._tx(self._stw(STALK_UP2, counter=4)))
    self.assertTrue(self._tx(self._stw(STALK_DN1, counter=4)))

  def test_ceiling_and_floor_use_di_cruise_set(self):
    self._ready(cruise=90.0, mph=85.0, counter=3)
    self.safety.set_timer(4_000_000)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=4)))
    self._init(PREAP_FLAG_STALK_ACC)
    self._ready(cruise=80.0, mph=60.0, counter=3)
    self.safety.set_timer(4_000_000)
    self.assertFalse(self._tx(self._stw(STALK_UP2, counter=4)))
    self._init(PREAP_FLAG_STALK_ACC)
    self._ready(cruise=18.0, mph=18.0, counter=3)
    self.safety.set_timer(4_000_000)
    self.assertFalse(self._tx(self._stw(STALK_DN1, counter=4)))
    self.assertFalse(self._tx(self._stw(STALK_DN2, counter=4)))
    self.assertTrue(self._tx(self._stw(STALK_CANCEL, counter=4)))

  def test_cancel_allowed_without_controls(self):
    self._ready(counter=3)
    self.safety.set_controls_allowed(False)
    self.safety.set_timer(5_000_000)
    self.assertTrue(self._tx(self._stw(STALK_CANCEL, counter=4)))
    self.assertTrue(self._tx(self._stw(STALK_IDLE, counter=0, crc=False)))

  def test_up_blocked_until_cruise_set_seen(self):
    self._engage()
    self._speed_mph(60)
    self._rx_stalk(2)
    self.safety.set_timer(6_000_000)
    self.assertFalse(self._tx(self._stw(STALK_UP1, counter=3)))
    self._cruise(55)
    self.assertTrue(self._tx(self._stw(STALK_UP1, counter=3)))


if __name__ == "__main__":
  unittest.main()
