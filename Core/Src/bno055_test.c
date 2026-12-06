#include "bno055_test.h"
#include <stdbool.h>

enum
{
  TEST_BUFFER_SIZE = 8,
  AXIS_Z = 0x04,
  AXES_XYZ = 0x07
};

/* Start with the independent Z-byte reads used during hardware debugging. */
volatile uint8_t testmode = BNO055_TEST_Z_SINGLE_BYTES;
volatile uint16_t active_testmode = UINT16_MAX; /* No test has run yet. */

/* Live Watch results. A zero byte count invalidates the current capture. */
volatile uint8_t data[TEST_BUFFER_SIZE];
volatile uint8_t data_count;
volatile uint16_t firmware_version;
volatile bool firmware_valid;
volatile int16_t rawx, rawy, rawz;
volatile float ax, ay, az;
volatile int16_t raw_wx, raw_wy, raw_wz;
volatile float wx, wy, wz;
volatile uint8_t valid_axes;
volatile bool stationary_check_enabled;
volatile uint32_t suspicious_data_count;

static const uint8_t configuration_registers[] = {
  BNO055_REG_PAGE_ID, BNO055_REG_UNIT_SEL, BNO055_REG_OPR_MODE, BNO055_REG_PWR_MODE,
  BNO055_REG_SYS_TRIGGER, BNO055_REG_AXIS_MAP_CONFIG, BNO055_REG_AXIS_MAP_SIGN
};

static HAL_StatusTypeDef ReadSingleBytes(I2C_HandleTypeDef *i2c, uint8_t start_reg,
                                         uint8_t *bytes, uint8_t length)
{
  /* Request each register in its own I2C transaction to compare with burst reads. */
  for (uint8_t i = 0; i < length; ++i)
  {
    HAL_StatusTypeDef status = BNO055_ReadRegisters(i2c, start_reg + i, &bytes[i], 1);
    if (status != HAL_OK)
    {
      return status;
    }
  }
  return HAL_OK;
}

static HAL_StatusTypeDef ReadConfiguration(I2C_HandleTypeDef *i2c, uint8_t *bytes)
{
  for (uint8_t i = 0; i < sizeof(configuration_registers); ++i)
  {
    HAL_StatusTypeDef status = BNO055_ReadRegisters(i2c, configuration_registers[i], &bytes[i], 1);
    if (status != HAL_OK)
    {
      return status;
    }
  }
  return HAL_OK;
}

/* Return the number of bytes from a complete transaction sequence. */
static uint8_t ReadTestData(I2C_HandleTypeDef *i2c, uint8_t selected_test,
                            uint8_t *bytes, uint16_t *version)
{
  uint8_t count;
  HAL_StatusTypeDef status;

  switch (selected_test)
  {
    case BNO055_TEST_FIRMWARE:
      count = 2;
      status = BNO055_ReadFirmwareVersion(i2c, bytes, version);
      break;
    case BNO055_TEST_ACC_BURST_6:
      count = BNO055_ACC_BYTE_COUNT;
      status = BNO055_ReadAccelerometer(i2c, bytes);
      break;
    case BNO055_TEST_ACC_BURST_8:
      /* The last two bytes address magnetometer X, which is inactive in ACCGYRO. */
      count = TEST_BUFFER_SIZE;
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_X_LSB, bytes, count);
      break;
    case BNO055_TEST_Z_BURST_2:
      count = 2;
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_Z_LSB, bytes, count);
      break;
    case BNO055_TEST_Z_MSB:
      /* The MSB alone is useful for inspecting the transfer on a logic analyzer. */
      count = 1;
      status = BNO055_ReadRegisters(i2c, BNO055_REG_ACC_Z_MSB, bytes, count);
      break;
    case BNO055_TEST_Z_SINGLE_BYTES:
      count = 2;
      status = ReadSingleBytes(i2c, BNO055_REG_ACC_Z_LSB, bytes, count);
      break;
    case BNO055_TEST_ACC_SINGLE_BYTES:
      count = BNO055_ACC_BYTE_COUNT;
      status = ReadSingleBytes(i2c, BNO055_REG_ACC_X_LSB, bytes, count);
      break;
    case BNO055_TEST_CONFIGURATION:
      count = sizeof(configuration_registers);
      status = ReadConfiguration(i2c, bytes);
      break;
    case BNO055_TEST_GYRO_BURST_6:
      count = BNO055_GYRO_BYTE_COUNT;
      status = BNO055_ReadGyroscope(i2c, bytes);
      break;
    case BNO055_TEST_GYRO_SINGLE_BYTES:
      count = BNO055_GYRO_BYTE_COUNT;
      status = ReadSingleBytes(i2c, BNO055_REG_GYR_X_LSB, bytes, count);
      break;
    default:
      return 0;
  }

  return status == HAL_OK ? count : 0;
}

static void PublishAcceleration(uint8_t selected_test, const uint8_t *bytes, uint8_t count)
{
  const bool xyz_test = selected_test == BNO055_TEST_ACC_BURST_6 ||
                        selected_test == BNO055_TEST_ACC_BURST_8 ||
                        selected_test == BNO055_TEST_ACC_SINGLE_BYTES;
  const bool z_test = selected_test == BNO055_TEST_Z_BURST_2 ||
                      selected_test == BNO055_TEST_Z_SINGLE_BYTES;
  if (count == 0 || (!xyz_test && !z_test))
  {
    rawx = rawy = rawz = 0;
    ax = ay = az = 0.0f;
    return;
  }

  /* A Z-only read starts at byte 0. An XYZ read puts Z at byte 4. */
  rawx = xyz_test ? BNO055_DecodeAxis(&bytes[0]) : 0;
  rawy = xyz_test ? BNO055_DecodeAxis(&bytes[2]) : 0;
  rawz = BNO055_DecodeAxis(&bytes[xyz_test ? 4 : 0]);
  ax = BNO055_AccelerationToMps2(rawx);
  ay = BNO055_AccelerationToMps2(rawy);
  az = BNO055_AccelerationToMps2(rawz);

  /* This check assumes a stationary sensor with a vertical Z axis. */
  if (stationary_check_enabled)
  {
    const float z = az;
    const float magnitude = z < 0.0f ? -z : z;
    if (magnitude < 7.0f || magnitude > 12.0f)
    {
      ++suspicious_data_count;
    }
  }
  valid_axes = xyz_test ? AXES_XYZ : AXIS_Z;
}

static void InvalidateTestResult(void)
{
  data_count = 0;
  firmware_valid = false;
  valid_axes = 0;
}

void BNO055_RunTest(I2C_HandleTypeDef *i2c)
{
  /* Use one debugger selection for the entire iteration. */
  const uint8_t selected_test = testmode;
  if (active_testmode != selected_test)
  {
    InvalidateTestResult();
    BNO055_ResetI2CDiagnostics();
    suspicious_data_count = 0;
    active_testmode = selected_test;
  }

  uint8_t bytes[TEST_BUFFER_SIZE];
  uint16_t version = 0;
  const uint8_t count = ReadTestData(i2c, selected_test, bytes, &version);

  InvalidateTestResult();
  for (uint8_t i = 0; i < sizeof(data); ++i)
  {
    data[i] = i < count ? bytes[i] : 0;
  }
  firmware_version = version;
  firmware_valid = selected_test == BNO055_TEST_FIRMWARE && count != 0;
  PublishAcceleration(selected_test, bytes, count);

  const bool gyro_test = selected_test == BNO055_TEST_GYRO_BURST_6 ||
                         selected_test == BNO055_TEST_GYRO_SINGLE_BYTES;
  if (gyro_test && count == BNO055_GYRO_BYTE_COUNT)
  {
    raw_wx = BNO055_DecodeAxis(&bytes[0]);
    raw_wy = BNO055_DecodeAxis(&bytes[2]);
    raw_wz = BNO055_DecodeAxis(&bytes[4]);
    wx = BNO055_AngularVelocityToDps(raw_wx);
    wy = BNO055_AngularVelocityToDps(raw_wy);
    wz = BNO055_AngularVelocityToDps(raw_wz);
  }
  else
  {
    raw_wx = raw_wy = raw_wz = 0;
    wx = wy = wz = 0.0f;
  }
  data_count = count;
}
