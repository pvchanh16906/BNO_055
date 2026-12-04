#ifndef BNO055_TEST_H
#define BNO055_TEST_H

#include <stdbool.h>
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
  BNO055_TEST_CONFIGURATION = 7
} BNO055_TestMode;

#define BNO055_TEST_BUFFER_SIZE 8U

/* Describes the usable bytes and decoded fields after a test completes. */
typedef struct
{
  uint8_t byte_count;
  uint8_t valid_axes;
  uint16_t firmware_version;
  bool firmware_valid;
} BNO055_TestResult;

/* Write a test ID from the debugger. The next polling iteration uses it. */
extern volatile uint8_t testmode;

/* Test 7 stores PAGE_ID, UNIT_SEL, OPR_MODE, PWR_MODE, SYS_TRIGGER,
 * AXIS_MAP_CONFIG and AXIS_MAP_SIGN in that order. All tests use Page 0. */
BNO055_TestResult BNO055_RunTest(I2C_HandleTypeDef *i2c, uint8_t selected_test,
                               uint8_t data[BNO055_TEST_BUFFER_SIZE]);

#endif
