#include "flash_reader.h"

#include <stdio.h>
#include <string.h>

/* Send a message through USART1 while protecting UART output */
static void FlashReader_Send(UART_HandleTypeDef *uart,
		SemaphoreHandle_t uartLock, const char *message) {
	if (xSemaphoreTake(uartLock, portMAX_DELAY) == pdTRUE) {
		HAL_UART_Transmit(uart, (uint8_t*) message, strlen(message),
		HAL_MAX_DELAY);

		xSemaphoreGive(uartLock);
	}
}

/* Check whether a complete 64-byte slot is erased */
static bool FlashReader_SlotErased(uint32_t address) {
	for (uint32_t i = 0; i < FLASH_RECORD_SIZE; i += 8U) {
		volatile const uint64_t *word = (volatile const uint64_t*) (address + i);

		if (*word != 0xFFFFFFFFFFFFFFFFULL) {
			return false;
		}
	}

	return true;
}

/* Count records with a valid completion marker */
uint32_t FlashReader_Count(SemaphoreHandle_t flashLock) {
	uint32_t count = 0;

	if (xSemaphoreTake(flashLock, portMAX_DELAY) != pdTRUE) {
		return 0;
	}

	for (uint32_t address = FLASH_STORAGE_START; address < FLASH_STORAGE_END;
			address += FLASH_RECORD_SIZE)
			{
		volatile const uint64_t *marker = (volatile const uint64_t*) (address
				+ 56U);

		if (*marker == FLASH_RECORD_MAGIC) {
			count++;
		}
	}

	xSemaphoreGive(flashLock);

	return count;
}

/* Display all valid records stored in Flash */
void FlashReader_ReadAll(UART_HandleTypeDef *uart, SemaphoreHandle_t uartLock,
		SemaphoreHandle_t flashLock) {
	char message[300];
	uint32_t count = 0;

	if (xSemaphoreTake(flashLock, portMAX_DELAY) != pdTRUE) {
		return;
	}

	FlashReader_Send(uart, uartLock,
			"\r\n========== FLASH DATA READBACK ==========\r\n");

	for (uint32_t address = FLASH_STORAGE_START; address < FLASH_STORAGE_END;
			address += FLASH_RECORD_SIZE)
			{
		volatile const uint64_t *marker = (volatile const uint64_t*) (address
				+ 56U);

		/* Ignore incomplete or unused records */
		if (*marker != FLASH_RECORD_MAGIC) {
			continue;
		}

		SensorRecord record;

		memcpy(&record, (const void*) address, sizeof(SensorRecord));

		snprintf(message, sizeof(message), "\r\nRecord: %lu\r\n"
				"Timestamp: %lu ms\r\n"
				"Temperature: %.2f C\r\n"
				"Pressure: %.2f hPa\r\n"
				"Altitude: %.2f m\r\n"
				"Acceleration (g): X=%.3f Y=%.3f Z=%.3f\r\n"
				"Gyroscope (deg/s): X=%.2f Y=%.2f Z=%.2f\r\n"
				"Total G-force: %.3f g\r\n", (unsigned long) record.sequence,
				(unsigned long) record.timestamp_ms, record.temperature_c,
				record.pressure_hpa, record.altitude_m, record.accel_g[0],
				record.accel_g[1], record.accel_g[2], record.angular_dps[0],
				record.angular_dps[1], record.angular_dps[2],
				record.magnitude_g);

		FlashReader_Send(uart, uartLock, message);

		count++;
	}

	if (count == 0) {
		FlashReader_Send(uart, uartLock,
				"\r\nNo valid sensor records found.\r\n");
	}

	snprintf(message, sizeof(message),
			"\r\n========== END OF READBACK (%lu records) ==========\r\n",
			(unsigned long) count);

	FlashReader_Send(uart, uartLock, message);

	xSemaphoreGive(flashLock);
}

/* Display Flash storage capacity and usage */
void FlashReader_PrintStatus(UART_HandleTypeDef *uart,
		SemaphoreHandle_t uartLock, SemaphoreHandle_t flashLock) {
	char message[256];

	uint32_t valid_records = 0;
	uint32_t next_address = FLASH_STORAGE_START;

	if (xSemaphoreTake(flashLock, portMAX_DELAY) != pdTRUE) {
		return;
	}

	for (uint32_t address = FLASH_STORAGE_START; address < FLASH_STORAGE_END;
			address += FLASH_RECORD_SIZE)
			{
		volatile const uint64_t *marker = (volatile const uint64_t*) (address
				+ 56U);

		if (*marker == FLASH_RECORD_MAGIC) {
			valid_records++;
		}

		if (!FlashReader_SlotErased(address)) {
			next_address = address + FLASH_RECORD_SIZE;
		}
	}

	uint32_t used_slots = (next_address - FLASH_STORAGE_START)
			/ FLASH_RECORD_SIZE;

	uint32_t remaining_slots = (FLASH_STORAGE_END - next_address)
			/ FLASH_RECORD_SIZE;

	snprintf(message, sizeof(message),
			"\r\n========== FLASH STORAGE STATUS ==========\r\n"
					"Valid records: %lu\r\n"
					"Used slots: %lu / 1024\r\n"
					"Remaining slots: %lu\r\n"
					"Storage capacity: 64 KB\r\n"
					"Next write address: 0x%08lX\r\n"
					"==========================================\r\n",
			(unsigned long) valid_records, (unsigned long) used_slots,
			(unsigned long) remaining_slots, (unsigned long) next_address);

	xSemaphoreGive(flashLock);

	FlashReader_Send(uart, uartLock, message);
}
