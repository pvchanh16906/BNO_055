#include "bno055_test.h"

/* Start with the independent Z-byte reads used during hardware debugging. */
volatile uint8_t testmode = BNO055_TEST_Z_SINGLE_BYTES;

static HAL_StatusTypeDef ReadSingleBytes(I2C_HandleTypeDef *i2c, uint8_t start_reg,
                                         uint8_t *data, uint8_t length)
{
  /* Request each register in its own I2C transaction to compare with burst reads. */
  for (uint8_t i = 0; i < length; ++i)
  {
    HAL_StatusTypeDef status = BNO055_ReadRegisters(i2c, start_reg + i, &data[i], 1);
    if (status != HAL_OK)
    {
      return status;
    }
  }
  return HAL_OK;
}

static HAL_StatusTypeDef ReadConfiguration(I2C_HandleTypeDef *i2c, uint8_t *data,
                                           uint8_t *byte_count)
{
  static const uint8_t registers[] = {
    BNO055_REG_PAGE_ID, BNO055_REG_UNIT_SEL, BNO055_REG_OPR_MODE, BNO055_REG_PWR_MODE,
    BNO055_REG_SYS_TRIGGER, BNO055_REG_AXIS_MAP_CONFIG, BNO055_REG_AXIS_MAP_SIGN
  };

  for (uint8_t i = 0; i < sizeof(registers); ++i)
  {
    HAL_StatusTypeDef status = BNO055_ReadRegisters(i2c, registers[i], &data[i], 1);
    if (status != HAL_OK)
    {
      return status;
    }
  }
  *byte_count = sizeof(registers);
  return HAL_OK;
}

BNO055_TestResult BNO055_RunTest(I2C_HandleTypeDef *i2c, uint8_t selected_test,
                               uint8_t data[BNO055_TEST_BUFFER_SIZE])
{
  BNO055_TestResult result = {0};
  HAL_StatusTypeDef status;

  switch (selected_test)
  {
    case BNO055_TEST_FIRMWARE:
      status = BNO055_ReadFirmwareVersion(i2c, data, &result.firmware_version);
      result.byte_count = 2;
      result.firmware_valid = true;
      break;
    case BNO055_TEST_ACC_BURST_6:
      status = BNO055_ReadAccelerometer(i2c, data);
      result.byte_count = BNO055_ACC_BYTE_COUNT;
      result.valid_axes = BNO055_AXES_XYZ;
      break;
    case BNO055_TEST_ACC_BURST_8:
      /* The last two bytes come from the magnetometer X registers. */
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_X_LSB, data, BNO055_TEST_BUFFER_SIZE);
      result.byte_count = BNO055_TEST_BUFFER_SIZE;
      result.valid_axes = BNO055_AXES_XYZ;
      break;
    case BNO055_TEST_Z_BURST_2:
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_Z_LSB, data, 2);
      result.byte_count = 2;
      result.valid_axes = BNO055_AXIS_Z;
      break;
    case BNO055_TEST_Z_MSB:
      /* The MSB alone is useful for inspecting the transfer on a logic analyzer. */
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_Z_MSB, data, 1);
      result.byte_count = 1;
      break;
    case BNO055_TEST_Z_SINGLE_BYTES:
      status = ReadSingleBytes(i2c, BNO055_REG_ACC_Z_LSB, data, 2);
      result.byte_count = 2;
      result.valid_axes = BNO055_AXIS_Z;
      break;
    case BNO055_TEST_ACC_SINGLE_BYTES:
      status = ReadSingleBytes(i2c, BNO055_REG_ACC_X_LSB, data, BNO055_ACC_BYTE_COUNT);
      result.byte_count = BNO055_ACC_BYTE_COUNT;
      result.valid_axes = BNO055_AXES_XYZ;
      break;
    case BNO055_TEST_CONFIGURATION:
      status = ReadConfiguration(i2c, data, &result.byte_count);
      break;
    default:
      return result;
  }

  /* Invalidate the whole result if any transaction in the test failed. */
  return status == HAL_OK ? result : (BNO055_TestResult){0};
}
