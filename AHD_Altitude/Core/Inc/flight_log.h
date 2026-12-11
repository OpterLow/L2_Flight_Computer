/**
  ******************************************************************************
  * @file    flight_log.h
  * @brief   Flight data logger for the on-board MX25R6435F 8 MB QSPI flash.
  *
  * Records are fixed 32-byte structs written one after another from address 0.
  * Erased flash reads 0xFF, so the first record whose magic field is not
  * FLIGHT_LOG_MAGIC marks the end of the log. On power-up the logger finds that
  * point and keeps appending, so a reset in flight does not overwrite data.
  ******************************************************************************
  */
#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32l4xx_hal.h"

#define FLIGHT_LOG_MAGIC        0xA55Au

/* Flight state stored in each record (FlightRecord.state). */
typedef enum {
  FLIGHT_STATE_CALIBRATING = 0,  /* averaging ground altitude after power-up  */
  FLIGHT_STATE_PAD         = 1,  /* waiting on the pad, logging at 1 Hz       */
  FLIGHT_STATE_BOOST_COAST = 2,  /* launch detected, logging every sample     */
  FLIGHT_STATE_DESCENT     = 3,  /* apogee passed, logging every sample       */
  FLIGHT_STATE_LANDED      = 4   /* back on the ground, logging at 1 Hz       */
} FlightState;

/* One logged sample: exactly 32 bytes, 8 records per 256-byte flash page. */
typedef struct __attribute__((packed)) {
  uint32_t time_ms;          /* HAL_GetTick() since power-up                  */
  float    pressure_hpa;     /* LPS22HB pressure                              */
  float    altitude_m;       /* altitude above the calibrated launch site     */
  int16_t  temp_c_x100;      /* HTS221 temperature, hundredths of a degree C  */
  uint16_t humidity_x10;     /* HTS221 relative humidity, tenths of a percent */
  int16_t  accel_mg[3];      /* LSM6DSL acceleration X/Y/Z, milli-g (+-16 g)  */
  int16_t  gyro_dps_x10[3];  /* LSM6DSL angular rate X/Y/Z, tenths of deg/s   */
  uint8_t  state;            /* FlightState when the sample was taken         */
  uint8_t  boot_count;       /* increments every power-up, splits flights     */
  uint16_t magic;            /* FLIGHT_LOG_MAGIC when the record is valid     */
} FlightRecord;

_Static_assert(sizeof(FlightRecord) == 32, "FlightRecord must be 32 bytes");

/* Start the flash and find where the existing log ends. */
bool     FlightLog_Init(void);

/* Queue one record. Full 256-byte pages are written to flash automatically.
 * Returns false once the flash is full or a write failed. */
bool     FlightLog_Append(const FlightRecord *rec);

/* Write any records still waiting in the RAM page buffer. */
bool     FlightLog_Flush(void);

/* Erase every 64 KB block that holds log data. Blocks for up to a few
 * seconds per block, so never call this in flight. */
bool     FlightLog_EraseAll(UART_HandleTypeDef *uart);

/* Print the whole log as CSV over the given UART. */
void     FlightLog_DumpCsv(UART_HandleTypeDef *uart);

uint32_t FlightLog_RecordCount(void);    /* records stored, including buffered */
uint32_t FlightLog_CapacityRecords(void);/* records the flash can hold         */
uint8_t  FlightLog_NextBootCount(void);  /* boot_count to use for this power-up */

#endif /* FLIGHT_LOG_H */
