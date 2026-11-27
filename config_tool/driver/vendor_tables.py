"""Vendor constants for NDrive Z1 / NMotion Transport Library.

Sources:
  [SDK]  introspected from nmotion_transport 0.1.10-beta (enums read at runtime)
  [DOCS] nmotion-docs.pages.dev, NDrive Z1 API/config pages for firmware 0.3.4/0.3.6
Anything marked [DOCS] is not yet verified against hardware.
"""

# [SDK] nmotion_transport.ret_status_t
STATUS_NAMES = {
    0: "RETURN_OK",
    1: "RETURN_ERROR",
    2: "RETURN_TIMEOUT",
    3: "RETURN_INVALID_ID",
    4: "RETURN_DEVICE_NOT_CONNECTED",
    5: "RETURN_INTERFACE_NOT_UP",
    6: "RETURN_WRONG_ARGUMENT",
}
STATUS_OK = 0

# [DOCS 0.3.6] CAN node IDs are 0 to 127; 0 is the default.
NODE_ID_MAX = 127

# [DOCS] getErrorCode() values
ERROR_NAMES = {
    0: "NO_ERROR",
    1: "DC_BUS_UNDER_VOLTAGE",
    2: "DC_BUS_OVER_VOLTAGE",
    3: "DC_BUS_OVER_REGEN_CURRENT",
    5: "INVALID_STATE",
    6: "ESTOP_REQUESTED",
    7: "PHASE_RESISTANCE_OUT_OF_RANGE",
    8: "PHASE_INDUCTANCE_OUT_OF_RANGE",
    9: "DRV_FAULT",
    10: "FOC_ERROR",
    12: "CURRENT_LIMIT_VIOLATION",
    13: "MOTOR_THERMISTOR_OVER_TEMP",
    14: "FET_THERMISTOR_OVER_TEMP",
    16: "UNKNOWN_PHASE_ESTIMATE",
    17: "UNBALANCED_PHASES",
    19: "UNSTABLE_CONTROLLER_GAIN",
    20: "SPINOUT_DETECTED",
    21: "CPR_POLEPAIRS_MISMATCH",
    22: "MOTOR_ENCODER_NO_RESPONSE",
    23: "OUTPUT_ENCODER_NO_RESPONSE",
    24: "OUTPUT_ENCODER_CPR_ERROR",
    25: "UNSUPPORTED_ENCODER_MODE",
    26: "INDEX_NOT_FOUND_YET",
    27: "ABS_SPI_TIMEOUT",
    28: "ABS_SPI_COM_FAIL",
    29: "ABS_SPI_NOT_READY",
    30: "HALL_ILLEGAL_STATE",
    255: "UNKNOWN_ERROR",
}

# [DOCS 0.3.4] getControllerMode() values (0.3.6 table not published; verify on hardware)
CONTROLLER_MODE_NAMES = {1: "TORQUE", 2: "VELOCITY", 3: "POSITION"}
# getControllerState() values. 0, 1, 6 and 8 are from the vendor's API reference (firmware 0.3.3). It does
# not list 4 and 7: those names describe what a driver on 0.3.3 did during runCalibrationSequence(), where
# 4 came first with the rotor still (phase resistance and inductance) and 7 followed while it turned.
CONTROLLER_STATE_NAMES = {0: "UNDEFINED", 1: "IDLE", 4: "MOTOR_CALIBRATION", 6: "INDEX_SEARCH",
                          7: "ENCODER_CALIBRATION", 8: "CLOSED_LOOP_CONTROL"}
# [DOCS] encoder_type values
ENCODER_TYPE_NAMES = {
    0: "TYPE_NONE", 1: "TYPE_ONBOARD_ENCODER", 2: "TYPE_INCREMENTAL",
    3: "TYPE_SPI_ABS_AMS", 4: "TYPE_SPI_ABS_MAXXX", 5: "TYPE_SPI_ABS_MUXXX",
    6: "TYPE_SPI_ABS_CUI", 7: "TYPE_SPI_ABS_AEAT", 8: "TYPE_SPI_ABS_RLS",
    9: "TYPE_SPI_ABS_MA600", 20: "TYPE_HALL_SENSOR",
}

# Calls that write EEPROM, reboot, calibrate, change bus identity, or latch the
# driver. Only the confirmed operations that need one of them may call it.
DENYLIST = frozenset({
    "saveConfigurations", "eraseConfigurations", "importConfiguration",
    "rebootDriver", "enterDFUMode", "flash",
    "runCalibrationSequence", "runEncoderCalibration", "runEncoderIndexSearch",
    "runEncoderMatching", "runMAxxxOffAxisCalibration", "clearMAxxxOffAxisCalibration",
    "setNodeId", "setCANBaudRate", "emergencyStop",
    "setCurrentPositionToZero", "setCurrentPostionToZero", "setCurrentPositionAs",
    "setMAxxxSPIRegister", "setMAxxxBCTValue", "setMAxxxTrimmingSettings",
    "setMAxxxFilterWindow",
    # NLink interface-level writes
    "saveConfiguration", "eraseConfiguration", "rebootNLink", "setAsDevice",
})

# Driver getters that are side-effect free with no arguments. A guarded driver may
# call these; anything else must be explicitly allowed.
READ_ONLY_GETTERS = (
    "isConnected",
    "getFirmwareVersion", "getFirmwareCommit", "getHardwareVersion",
    "getErrorCode", "getDebugErrorCode", "getDriverFault",
    "getControllerMode", "getControllerState", "getMotorState",
    "getCANCommunicationStatus", "getNodeId",
    "getBusVoltage", "getBusCurrent", "getBrakeCurrent",
    "getDriverTemperature", "getMotorTemperature",
    "getMotorParameters", "getMotorPhaseParameters",
    "getMotorCalibrationParameters",
    "getMotorEncoderConfiguration", "getMotorEncoderState", "getMotorEncoderBandwidth",
    "getOutputEncoderConfiguration", "getOutputEncoderState",
    "getGearBoxParameters", "getZeroPosition", "getStartupConfigs",
    "getPositionControllerGain", "getVelocityControllerGains",
    "getCurrentControllerBandwidth", "getCurrentControllerGains",
    "getCurrentFilter", "getEncoderDataFilter",
    "getDCBusTripLevels", "getRegenCurrentTripLevel",
    "getBrakeResistorState", "getMotorThermistorConfiguration",
    "getTrajectoryDoneStatus",
    "getOutputPosition", "getOutputVelocity", "getOutputTorque",
    "getMotorPosition", "getMotorVelocity", "getMotorTorque",
    "getIdqCurrents", "getMotorPhaseCurrents",
    "getMotorEncoderRawData",
)


def status_name(code: int) -> str:
    return STATUS_NAMES.get(int(code), f"UNKNOWN_STATUS_{code}")


def error_name(code: int) -> str:
    return ERROR_NAMES.get(int(code), f"UNLISTED_ERROR_{code}")
