"""
NAP (NotAutopilot) Parameter Keys

Single source of truth for all NAP param key names used by
the UI settings panel and Tesla Pre-AP car code.

Storage: openpilot Params system (params_keys.h)
"""


class NAPParamKeys:
  # Longitudinal Control
  ADAPTIVE_ACCEL = "NAPAdaptiveAccel"
  ONE_PEDAL_LONG = "NAPOnePedalLong"
  PEDAL_ENABLED = "NAPPedalEnabled"
  # No-pedal stalk cruise. Default off. Force is dev-only (0 = follow the toggle).
  STALK_ACC = "NAPStalkAcc"
  STALK_ACC_FORCE = "NAPStalkAccForce"
  FOLLOW_DISTANCE = "NAPFollowDistance"
  FOLLOW_DISTANCE_CITY = "NAPFollowDistanceCity"
  FOLLOW_DISTANCE_HWY = "NAPFollowDistanceHwy"
  FOLLOW_DISTANCE_SPLIT_MIGRATED = "NAPFollowDistanceSplitMigrated"
  # Pedal Hardware
  PEDAL_PROFILE = "NAPPedalProfile"
  PEDAL_CAN_BUS = "NAPPedalCanBus"
  PEDAL_CALIB_DONE = "NAPPedalCalibDone"
  PEDAL_CALIB_MIN = "NAPPedalCalibMin"
  PEDAL_CALIB_MAX = "NAPPedalCalibMax"
  PEDAL_CALIB_FACTOR = "NAPPedalCalibFactor"
  PEDAL_CALIB_ZERO = "NAPPedalCalibZero"

  # Radar
  RADAR_ENABLED = "NAPRadarEnabled"
  RADAR_HUD = "NAPRadarHud"
  RADAR_IGNORE_HW_FAIL = "NAPRadarIgnoreHwFail"
  RADAR_BEHIND_NOSECONE = "NAPRadarBehindNosecone"
  RADAR_OFFSET = "NAPRadarOffset"
  RADAR_DONOR_VIN = "NAPRadarDonorVin"
  RADAR_EPAS_TYPE = "NAPRadarEpasType"
  RADAR_POSITION = "NAPRadarPosition"
  RADAR_READ_VIN = "NAPRadarReadVin"
  RADAR_VIN_READ_STATUS = "NAPRadarVinReadStatus"

  # iBooster / Braking
  IBOOSTER_ENABLED = "NAPiBoosterEnabled"
  BRAKE_FACTOR = "NAPBrakeFactor"

  # Advanced
  FORCE_PRE_AP = "NAPForcePreAP"


# Default values matching params_keys.h declarations
DEFAULTS = {
  NAPParamKeys.ADAPTIVE_ACCEL: True,
  NAPParamKeys.ONE_PEDAL_LONG: False,
  NAPParamKeys.PEDAL_ENABLED: False,
  NAPParamKeys.STALK_ACC: False,
  NAPParamKeys.STALK_ACC_FORCE: 0,
  NAPParamKeys.FOLLOW_DISTANCE: 4,
  NAPParamKeys.FOLLOW_DISTANCE_CITY: 4,
  NAPParamKeys.FOLLOW_DISTANCE_HWY: 4,
  NAPParamKeys.FOLLOW_DISTANCE_SPLIT_MIGRATED: False,
  NAPParamKeys.PEDAL_PROFILE: 4,
  NAPParamKeys.PEDAL_CAN_BUS: 2,
  NAPParamKeys.PEDAL_CALIB_DONE: False,
  NAPParamKeys.PEDAL_CALIB_MIN: -3.0,
  NAPParamKeys.PEDAL_CALIB_MAX: 99.6,
  NAPParamKeys.PEDAL_CALIB_FACTOR: 1.0,
  NAPParamKeys.PEDAL_CALIB_ZERO: 0.0,
  NAPParamKeys.RADAR_ENABLED: False,
  NAPParamKeys.RADAR_HUD: False,
  NAPParamKeys.RADAR_IGNORE_HW_FAIL: False,
  NAPParamKeys.RADAR_BEHIND_NOSECONE: False,
  NAPParamKeys.RADAR_OFFSET: 0.0,
  NAPParamKeys.RADAR_DONOR_VIN: "",
  NAPParamKeys.RADAR_EPAS_TYPE: 0,
  NAPParamKeys.RADAR_POSITION: 0,
  NAPParamKeys.IBOOSTER_ENABLED: False,
  NAPParamKeys.BRAKE_FACTOR: 1.0,
  NAPParamKeys.FORCE_PRE_AP: False,
}
