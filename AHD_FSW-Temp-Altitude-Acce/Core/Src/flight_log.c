/**
  ******************************************************************************
  * @file    flight_log.c
  * @brief   Flight data logger for the on-board MX25R6435F 8 MB QSPI flash.
  *          See flight_log.h for the record format.
  ******************************************************************************
  */
#include "flight_log.h"

#include <stdio.h>
#include <string.h>
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_qspi.h"
#include "../../Drivers/BSP/Components/mx25r6435f/mx25r6435f.h"

#define LOG_FLASH_SIZE   MX25R6435F_FLASH_SIZE   /* 8 MB      */
#define LOG_BLOCK_SIZE   MX25R6435F_BLOCK_SIZE   /* 64 KB     */
#define LOG_PAGE_SIZE    MX25R6435F_PAGE_SIZE    /* 256 bytes */
#define RECORD_SIZE      ((uint32_t)sizeof(FlightRecord))

static bool     s_ready;
static bool     s_failed;
static uint32_t s_flash_addr;              /* first address not yet written   */
static uint8_t  s_page[LOG_PAGE_SIZE];     /* records waiting to be written   */
static uint32_t s_page_fill;               /* bytes used in s_page            */
static uint8_t  s_last_boot_count = 0xFF;  /* boot_count of the newest record */

static void uart_print(UART_HandleTypeDef *uart, const char *text)
{
  if (uart != NULL) {
    HAL_UART_Transmit(uart, (uint8_t *)text, (uint16_t)strlen(text), 100);
  }
}

static bool read_record(uint32_t index, FlightRecord *rec)
{
  return BSP_QSPI_Read((uint8_t *)rec, index * RECORD_SIZE, RECORD_SIZE) == QSPI_OK;
}

static bool record_valid(uint32_t index)
{
  FlightRecord rec;
  return read_record(index, &rec) && rec.magic == FLIGHT_LOG_MAGIC;
}

uint32_t FlightLog_CapacityRecords(void)
{
  return LOG_FLASH_SIZE / RECORD_SIZE;
}

uint32_t FlightLog_RecordCount(void)
{
  return (s_flash_addr + s_page_fill) / RECORD_SIZE;
}

uint8_t FlightLog_NextBootCount(void)
{
  return (uint8_t)(s_last_boot_count + 1u);   /* 0xFF + 1 wraps to 0 on a fresh log */
}

bool FlightLog_Init(void)
{
  s_ready = false;
  s_failed = false;
  s_page_fill = 0;
  s_flash_addr = 0;
  s_last_boot_count = 0xFF;

  if (BSP_QSPI_Init() != QSPI_OK) {
    return false;
  }

  /* Records are written back to back, so valid records form one run starting
   * at index 0. Binary search finds the first empty slot in ~18 reads. */
  uint32_t lo = 0;
  uint32_t hi = FlightLog_CapacityRecords();
  while (lo < hi) {
    uint32_t mid = lo + (hi - lo) / 2u;
    if (record_valid(mid)) {
      lo = mid + 1u;
    } else {
      hi = mid;
    }
  }
  s_flash_addr = lo * RECORD_SIZE;

  if (lo > 0u) {
    FlightRecord last;
    if (read_record(lo - 1u, &last)) {
      s_last_boot_count = last.boot_count;
    }
  }

  s_ready = true;
  return true;
}

bool FlightLog_Flush(void)
{
  if (!s_ready || s_failed) {
    return false;
  }
  if (s_page_fill == 0u) {
    return true;
  }
  /* NOR flash can program the rest of a partly written page, as long as the
   * bytes are still erased, so a flush in the middle of a page is fine. */
  if (BSP_QSPI_Write(s_page, s_flash_addr, s_page_fill) != QSPI_OK) {
    s_failed = true;
    return false;
  }
  s_flash_addr += s_page_fill;
  s_page_fill = 0;
  return true;
}

bool FlightLog_Append(const FlightRecord *rec)
{
  if (!s_ready || s_failed) {
    return false;
  }
  if (s_flash_addr + s_page_fill + RECORD_SIZE > LOG_FLASH_SIZE) {
    return false;   /* flash full: stop logging, keep what is there */
  }

  memcpy(&s_page[s_page_fill], rec, RECORD_SIZE);
  s_page[s_page_fill + RECORD_SIZE - 2u] = (uint8_t)(FLIGHT_LOG_MAGIC & 0xFFu);
  s_page[s_page_fill + RECORD_SIZE - 1u] = (uint8_t)(FLIGHT_LOG_MAGIC >> 8);
  s_page_fill += RECORD_SIZE;

  /* Write as soon as the buffer reaches the end of a flash page. */
  if (((s_flash_addr + s_page_fill) % LOG_PAGE_SIZE) == 0u) {
    return FlightLog_Flush();
  }
  return true;
}

bool FlightLog_EraseAll(UART_HandleTypeDef *uart)
{
  char line[64];

  if (!s_ready) {
    return false;
  }
  FlightLog_Flush();

  uint32_t blocks = (s_flash_addr + LOG_BLOCK_SIZE - 1u) / LOG_BLOCK_SIZE;
  if (blocks == 0u) {
    blocks = 1u;   /* clear block 0 anyway in case of a half-written record */
  }

  for (uint32_t b = 0; b < blocks; ++b) {
    snprintf(line, sizeof line, "Erasing block %lu of %lu\r\n",
             (unsigned long)(b + 1u), (unsigned long)blocks);
    uart_print(uart, line);
    if (BSP_QSPI_Erase_Block(b * LOG_BLOCK_SIZE) != QSPI_OK) {
      uart_print(uart, "Erase FAILED\r\n");
      return false;
    }
  }

  s_flash_addr = 0;
  s_page_fill = 0;
  s_failed = false;
  s_last_boot_count = 0xFF;
  uart_print(uart, "Erase done, log is empty\r\n");
  return true;
}

void FlightLog_DumpCsv(UART_HandleTypeDef *uart)
{
  char line[200];
  FlightRecord rec;

  FlightLog_Flush();
  uint32_t count = s_flash_addr / RECORD_SIZE;

  uart_print(uart, "#BEGIN_LOG\r\n");
  uart_print(uart, "boot,time_ms,state,pressure_hpa,altitude_m,temp_c,humidity_pct,"
                   "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps\r\n");

  for (uint32_t i = 0; i < count; ++i) {
    if (!read_record(i, &rec) || rec.magic != FLIGHT_LOG_MAGIC) {
      snprintf(line, sizeof line, "#bad record at index %lu\r\n", (unsigned long)i);
      uart_print(uart, line);
      continue;
    }
    snprintf(line, sizeof line,
             "%u,%lu,%u,%.2f,%.2f,%.2f,%.1f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f\r\n",
             (unsigned)rec.boot_count, (unsigned long)rec.time_ms, (unsigned)rec.state,
             rec.pressure_hpa, rec.altitude_m,
             rec.temp_c_x100 / 100.0f, rec.humidity_x10 / 10.0f,
             rec.accel_mg[0] / 1000.0f, rec.accel_mg[1] / 1000.0f, rec.accel_mg[2] / 1000.0f,
             rec.gyro_dps_x10[0] / 10.0f, rec.gyro_dps_x10[1] / 10.0f, rec.gyro_dps_x10[2] / 10.0f);
    uart_print(uart, line);
  }

  snprintf(line, sizeof line, "#END_LOG %lu records\r\n", (unsigned long)count);
  uart_print(uart, line);
}
