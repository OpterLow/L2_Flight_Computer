#ifndef FLASH_READER_H
#define FLASH_READER_H

#include "stm32l4xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stdint.h>
#include <stdbool.h>

/* Reserved internal Flash storage region */
#define FLASH_STORAGE_START       0x081F0000U
#define FLASH_STORAGE_END         0x08200000U
#define FLASH_STORAGE_PAGE_SIZE   4096U
#define FLASH_STORAGE_PAGE_COUNT  16U
#define FLASH_STORAGE_BANK        FLASH_BANK_2
#define FLASH_STORAGE_START_PAGE  240U

#define FLASH_RECORD_SIZE         64U
#define FLASH_RECORD_MAGIC        0x53454E534F524543ULL

/* Must match the record written by main.c */
typedef struct {
	uint32_t sequence;
	uint32_t timestamp_ms;
	uint32_t status_flags;
	uint32_t reserved;

	float temperature_c;
	float pressure_hpa;
	float altitude_m;

	float accel_g[3];
	float angular_dps[3];
	float magnitude_g;
} SensorRecord;

/* Functions for retrieving saved records */
uint32_t FlashReader_Count(SemaphoreHandle_t flashLock);

void FlashReader_ReadAll(UART_HandleTypeDef *uart, SemaphoreHandle_t uartLock,
		SemaphoreHandle_t flashLock);

void FlashReader_PrintStatus(UART_HandleTypeDef *uart,
		SemaphoreHandle_t uartLock, SemaphoreHandle_t flashLock);

#endif
