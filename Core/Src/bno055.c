#include "bno055.h"

/* STM32 HAL expects the 7-bit device address shifted left by one bit. */
#define BNO055_I2C_ADDRESS (0x29U << 1)
#define BNO055_I2C_TIMEOUT_MS 100U
#define BNO055_STARTUP_DELAY_MS 1000U
#define BNO055_MODE_DELAY_MS 20U
#define BNO055_UNIT_SEL_MPS2 0x00U /* Also selects degrees/s for the gyroscope. */

volatile BNO055_I2CDiagnostics i2c_diagnostics;

void BNO055_RecordI2CResult(HAL_StatusTypeDef status, uint32_t error_code)
{
  i2c_diagnostics.status = status;
  i2c_diagnostics.error_code = error_code;
  /* Count successful bus transfers independently of sample quality. */
  if (status == HAL_OK)
  {
    ++i2c_diagnostics.success_count;
  }
  else
  {
    ++i2c_diagnostics.failure_count;
  }
  ++i2c_diagnostics.transaction_count;
}

void BNO055_ResetI2CDiagnostics(void)
{
  i2c_diagnostics = (BNO055_I2CDiagnostics){0};
}

HAL_StatusTypeDef BNO055_ReadRegisters(I2C_HandleTypeDef *i2c, uint8_t reg,
                                     uint8_t *buffer, uint16_t length)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(i2c, BNO055_I2C_ADDRESS, reg,
                                            I2C_MEMADD_SIZE_8BIT, buffer, length,
                                            BNO055_I2C_TIMEOUT_MS);
  BNO055_RecordI2CResult(status, HAL_I2C_GetError(i2c));
  return status;
}

HAL_StatusTypeDef BNO055_ReadRegistersIT(I2C_HandleTypeDef *i2c, uint8_t reg,
                                       uint8_t *buffer, uint16_t length)
{
  return HAL_I2C_Mem_Read_IT(i2c, BNO055_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                             buffer, length);
}

HAL_StatusTypeDef BNO055_WriteRegister(I2C_HandleTypeDef *i2c, uint8_t reg, uint8_t value)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(i2c, BNO055_I2C_ADDRESS, reg,
                                             I2C_MEMADD_SIZE_8BIT, &value, 1,
                                             BNO055_I2C_TIMEOUT_MS);
  BNO055_RecordI2CResult(status, HAL_I2C_GetError(i2c));
  return status;
}

HAL_StatusTypeDef BNO055_SelectPage(I2C_HandleTypeDef *i2c, uint8_t page)
{
  return BNO055_WriteRegister(i2c, BNO055_REG_PAGE_ID, page);
}

HAL_StatusTypeDef BNO055_SetOperatingMode(I2C_HandleTypeDef *i2c, uint8_t mode)
{
  HAL_StatusTypeDef status = BNO055_WriteRegister(i2c, BNO055_REG_OPR_MODE, mode);
  if (status == HAL_OK)
  {
    /* The sensor needs time to apply the new mode after the write completes. */
    HAL_Delay(BNO055_MODE_DELAY_MS);
  }
  return status;
}

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *i2c, uint8_t operating_mode)
{
  /* Wait for startup, then select Page 0 before configuring the sensor. */
  HAL_Delay(BNO055_STARTUP_DELAY_MS);

  HAL_StatusTypeDef status = BNO055_SelectPage(i2c, BNO055_PAGE_0);
  if (status != HAL_OK)
  {
    return status;
  }

  /* Enter CONFIGMODE before changing the output units. */
  status = BNO055_SetOperatingMode(i2c, BNO055_MODE_CONFIG);
  if (status != HAL_OK)
  {
    return status;
  }

  status = BNO055_WriteRegister(i2c, BNO055_REG_UNIT_SEL, BNO055_UNIT_SEL_MPS2);
  if (status != HAL_OK)
  {
    return status;
  }

  return BNO055_SetOperatingMode(i2c, operating_mode);
}

HAL_StatusTypeDef BNO055_ReadFirmwareVersion(I2C_HandleTypeDef *i2c,
                                           uint8_t bytes[2], uint16_t *version)
{
  /* Use two independent reads so firmware identification does not depend on burst reads. */
  for (uint8_t i = 0; i < 2; ++i)
  {
    HAL_StatusTypeDef status = BNO055_ReadRegisters(i2c, BNO055_REG_SW_REV_ID_LSB + i,
                                                  &bytes[i], 1);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  *version = (uint16_t)(((uint16_t)bytes[1] << 8) | bytes[0]);
  return HAL_OK;
}

HAL_StatusTypeDef BNO055_ReadAccelerometer(I2C_HandleTypeDef *i2c,
                                          uint8_t data[BNO055_ACC_BYTE_COUNT])
{
  /* BNO055 advances the register address and returns X, Y and Z in one read. */
  return BNO055_ReadRegisters(i2c, BNO055_REG_ACC_X_LSB, data, BNO055_ACC_BYTE_COUNT);
}

HAL_StatusTypeDef BNO055_ReadGyroscope(I2C_HandleTypeDef *i2c,
                                      uint8_t data[BNO055_GYRO_BYTE_COUNT])
{
  return BNO055_ReadRegisters(i2c, BNO055_REG_GYR_X_LSB, data, BNO055_GYRO_BYTE_COUNT);
}

int16_t BNO055_DecodeAxis(const uint8_t bytes[2])
{
  return (int16_t)(((uint16_t)bytes[1] << 8) | bytes[0]);
}

float BNO055_AccelerationToMps2(int16_t raw)
{
  /* With UNIT_SEL set for m/s^2, 100 counts represent 1 m/s^2. */
  return raw / 100.0f;
}

float BNO055_AngularVelocityToDps(int16_t raw)
{
  /* With UNIT_SEL set for degrees/s, 16 counts represent 1 degree/s. */
  return raw / 16.0f;
}
