#ifndef BNO055_H
#define BNO055_H

#include "stm32f1xx_hal.h"

/* Page 0 register addresses. PAGE_ID is accessible from either page. */
enum
{
  BNO055_REG_SW_REV_ID_LSB = 0x04,
  BNO055_REG_PAGE_ID = 0x07,
  BNO055_REG_ACC_X_LSB = 0x08,
  BNO055_REG_ACC_Z_LSB = 0x0C,
  BNO055_REG_ACC_Z_MSB = 0x0D,
  BNO055_REG_GYR_X_LSB = 0x14,
  BNO055_REG_UNIT_SEL = 0x3B,
  BNO055_REG_OPR_MODE = 0x3D,
  BNO055_REG_PWR_MODE = 0x3E,
  BNO055_REG_SYS_TRIGGER = 0x3F,
  BNO055_REG_AXIS_MAP_CONFIG = 0x41,
  BNO055_REG_AXIS_MAP_SIGN = 0x42,

  BNO055_PAGE_0 = 0x00,
  BNO055_MODE_CONFIG = 0x00,
  BNO055_MODE_ACCMAG = 0x04,
  BNO055_MODE_ACCGYRO = 0x05,
  BNO055_ACC_BYTE_COUNT = 6,
  BNO055_GYRO_BYTE_COUNT = 6
};

/* Last HAL result and counts of individual I2C transactions. */
typedef struct
{
  HAL_StatusTypeDef status;
  uint32_t error_code;
  uint32_t transaction_count;
  uint32_t success_count;
  uint32_t failure_count;
} BNO055_I2CDiagnostics;

extern volatile BNO055_I2CDiagnostics i2c_diagnostics;

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *i2c, uint8_t operating_mode);
/* Read consecutive bytes starting at reg on the currently selected page. */
HAL_StatusTypeDef BNO055_ReadRegisters(I2C_HandleTypeDef *i2c, uint8_t reg,
                                     uint8_t *buffer, uint16_t length);
/* Start a read with a persistent buffer after checking that I2C is ready and idle. */
HAL_StatusTypeDef BNO055_ReadRegistersIT(I2C_HandleTypeDef *i2c, uint8_t reg,
                                       uint8_t *buffer, uint16_t length);
HAL_StatusTypeDef BNO055_WriteRegister(I2C_HandleTypeDef *i2c, uint8_t reg, uint8_t value);
HAL_StatusTypeDef BNO055_SelectPage(I2C_HandleTypeDef *i2c, uint8_t page);

/* These operations expect Page 0 to be selected. */
HAL_StatusTypeDef BNO055_SetOperatingMode(I2C_HandleTypeDef *i2c, uint8_t mode);
HAL_StatusTypeDef BNO055_ReadFirmwareVersion(I2C_HandleTypeDef *i2c,
                                           uint8_t bytes[2], uint16_t *version);
HAL_StatusTypeDef BNO055_ReadAccelerometer(I2C_HandleTypeDef *i2c,
                                          uint8_t data[BNO055_ACC_BYTE_COUNT]);
HAL_StatusTypeDef BNO055_ReadGyroscope(I2C_HandleTypeDef *i2c,
                                      uint8_t data[BNO055_GYRO_BYTE_COUNT]);

/* Decode one signed axis value stored low byte first. */
int16_t BNO055_DecodeAxis(const uint8_t bytes[2]);
float BNO055_AccelerationToMps2(int16_t raw);
float BNO055_AngularVelocityToDps(int16_t raw);
void BNO055_ResetI2CDiagnostics(void);
void BNO055_RecordI2CResult(HAL_StatusTypeDef status, uint32_t error_code);

#endif
