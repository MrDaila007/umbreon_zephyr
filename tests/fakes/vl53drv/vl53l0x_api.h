#pragma once
/* Minimal host stand-in for the ST VL53L0X API/platform types and prototypes
 * used by modules/vl53l0x_enhanced (tests/test_vl53_driver.c defines the
 * functions as timed fakes). */
#include <fake_zephyr.h>
typedef int8_t VL53L0X_Error;
typedef uint32_t FixPoint1616_t;
#define VL53L0X_ERROR_CONTROL_INTERFACE ((VL53L0X_Error)-20)
typedef enum {
	VL53L0X_DEVICEMODE_SINGLE_RANGING = 0,
	VL53L0X_DEVICEMODE_CONTINUOUS_RANGING = 1,
} VL53L0X_DeviceModes;
enum { VL53L0X_VCSEL_PERIOD_PRE_RANGE, VL53L0X_VCSEL_PERIOD_FINAL_RANGE };
enum { VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE };
typedef struct {
	uint16_t RangeMilliMeter, RangeDMaxMilliMeter;
	uint8_t RangeStatus;
	FixPoint1616_t SignalRateRtnMegaCps, AmbientRateRtnMegaCps;
	uint16_t EffectiveSpadRtnCount;
} VL53L0X_RangingMeasurementData_t;
typedef struct {
	uint8_t I2cDevAddr;
	const struct device *i2c;
} VL53L0X_Dev_t;
typedef VL53L0X_Dev_t *VL53L0X_DEV;

VL53L0X_Error VL53L0X_DataInit(VL53L0X_DEV);
VL53L0X_Error VL53L0X_StaticInit(VL53L0X_DEV);
VL53L0X_Error VL53L0X_PerformRefCalibration(VL53L0X_DEV, uint8_t *, uint8_t *);
VL53L0X_Error VL53L0X_PerformRefSpadManagement(VL53L0X_DEV, uint32_t *, uint8_t *);
VL53L0X_Error VL53L0X_SetDeviceMode(VL53L0X_DEV, VL53L0X_DeviceModes);
VL53L0X_Error VL53L0X_SetDeviceAddress(VL53L0X_DEV, uint8_t);
VL53L0X_Error VL53L0X_SetLimitCheckEnable(VL53L0X_DEV, uint16_t, uint8_t);
VL53L0X_Error VL53L0X_SetLimitCheckValue(VL53L0X_DEV, uint16_t, FixPoint1616_t);
VL53L0X_Error VL53L0X_GetLimitCheckValue(VL53L0X_DEV, uint16_t, FixPoint1616_t *);
VL53L0X_Error VL53L0X_SetMeasurementTimingBudgetMicroSeconds(VL53L0X_DEV, uint32_t);
VL53L0X_Error VL53L0X_GetMeasurementTimingBudgetMicroSeconds(VL53L0X_DEV, uint32_t *);
VL53L0X_Error VL53L0X_SetVcselPulsePeriod(VL53L0X_DEV, uint8_t, uint8_t);
VL53L0X_Error VL53L0X_GetVcselPulsePeriod(VL53L0X_DEV, uint8_t, uint8_t *);
VL53L0X_Error VL53L0X_SetInterMeasurementPeriodMilliSeconds(VL53L0X_DEV, uint32_t);
VL53L0X_Error VL53L0X_GetInterMeasurementPeriodMilliSeconds(VL53L0X_DEV, uint32_t *);
VL53L0X_Error VL53L0X_SetOffsetCalibrationDataMicroMeter(VL53L0X_DEV, int32_t);
VL53L0X_Error VL53L0X_GetOffsetCalibrationDataMicroMeter(VL53L0X_DEV, int32_t *);
VL53L0X_Error VL53L0X_SetXTalkCompensationRateMegaCps(VL53L0X_DEV, FixPoint1616_t);
VL53L0X_Error VL53L0X_GetXTalkCompensationRateMegaCps(VL53L0X_DEV, FixPoint1616_t *);
VL53L0X_Error VL53L0X_StartMeasurement(VL53L0X_DEV);
VL53L0X_Error VL53L0X_StopMeasurement(VL53L0X_DEV);
VL53L0X_Error VL53L0X_PerformSingleRangingMeasurement(VL53L0X_DEV, VL53L0X_RangingMeasurementData_t *);
VL53L0X_Error VL53L0X_GetMeasurementDataReady(VL53L0X_DEV, uint8_t *);
VL53L0X_Error VL53L0X_GetRangingMeasurementData(VL53L0X_DEV, VL53L0X_RangingMeasurementData_t *);
VL53L0X_Error VL53L0X_ClearInterruptMask(VL53L0X_DEV, uint32_t);
VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV, uint8_t, uint16_t *);
