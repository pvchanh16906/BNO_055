#ifndef BNO055_TEST_H
#define BNO055_TEST_H

#include "bno055.h"

typedef enum
{
  BNO055_TEST_FIRMWARE = 0,
  BNO055_TEST_ACC_BURST_6 = 1,
  BNO055_TEST_ACC_BURST_8 = 2,
  BNO055_TEST_Z_BURST_2 = 3,
  BNO055_TEST_Z_MSB = 4,
  BNO055_TEST_Z_SINGLE_BYTES = 5,
  BNO055_TEST_ACC_SINGLE_BYTES = 6,
  BNO055_TEST_CONFIGURATION = 7,
  BNO055_TEST_GYRO_BURST_6 = 8,
  BNO055_TEST_GYRO_SINGLE_BYTES = 9
} BNO055_TestMode;

/* Write a test ID from the debugger. The next polling iteration uses it. */
extern volatile uint8_t testmode;

/* Run the current testmode and publish its Live Watch result. All tests use Page 0.
 * Test 7 stores PAGE_ID, UNIT_SEL, OPR_MODE, PWR_MODE, SYS_TRIGGER,
 * AXIS_MAP_CONFIG and AXIS_MAP_SIGN in that order. */
void BNO055_RunTest(I2C_HandleTypeDef *i2c);

#endif
