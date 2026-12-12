/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : A flight Software that collects temperature, altitude, acceleration, and orientation
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "imu.h"
#include "stm32l4s5i_iot01.h"
#include "stm32l4s5i_iot01_psensor.h"
#include "stm32l4s5i_iot01_tsensor.h"
#include "stm32l4s5i_iot01_accelero.h"
#include "stm32l4s5i_iot01_gyro.h"
#include "stm32l4xx_hal_flash.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "flash_reader.h"
#include <ctype.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Indicates that altitude calibration has completed */
#define SENSOR_FLAG_ALTITUDE_VALID  (1U << 0)

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

DFSDM_Channel_HandleTypeDef hdfsdm1_channel2;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

OSPI_HandleTypeDef hospi1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

static SemaphoreHandle_t flashLock;
/* USER CODE BEGIN PV */

/* Mutex prevents multiple tasks from transmitting simultaneously */
static SemaphoreHandle_t uartLock;

/* Queue containing complete sensor records */
static QueueHandle_t storage_queue;

/* Queue containing the latest IMU sample for telemetry */
static QueueHandle_t latest_sample;

/* Counts complete sensor records that could not be queued */
static uint32_t storage_drops;

/* Sequence number for complete sensor records */
/* Counts complete records generated during this firmware session */
static volatile uint32_t sensor_record_sequence;

/* Controls whether continuous sensor telemetry is displayed */
static volatile bool live_mode = false;

/* Temporarily suppresses telemetry while a command is being entered */
static volatile bool command_input_active = false;

static uint32_t records_consumed = 0;

/* Flash storage diagnostics */
static volatile uint32_t flash_write_failures = 0;
static volatile uint32_t flash_full_drops = 0;
static volatile bool flash_storage_full = false;

/* Prevent new records from entering storage during a Flash erase */
static volatile bool flash_clear_in_progress = false;

/* Task handles used to safely pause tasks during Flash erase */
static TaskHandle_t telemetryTaskHandle = NULL;
static TaskHandle_t storageTaskHandle = NULL;

static uint32_t Sensor_RecordsConsumed(void);

static uint32_t flash_next_address = FLASH_STORAGE_START;
static bool flash_storage_ready = false;
static volatile uint32_t flash_generation = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_OCTOSPI1_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI3_Init(void);
static void MX_UART4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_USB_Init(void);
static void StorageTask(void *argument);
/* USER CODE BEGIN PFP */

static void TelemetryRead(void *parameter);
static void collect(void *argument);
static void read_motion(ImuSample *sample);
static uint32_t Sensor_StorageDrops(void);
static bool FlashStorage_Init(void);
static bool FlashStorage_Write(const SensorRecord *record);
static void CommandTask(void *argument);
static bool FlashStorage_Clear(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Initialize Flash storage and locate the next unused record slot */
static bool FlashStorage_Init(void) {
	uint32_t address;
	uint32_t slot;
	bool slot_erased;

	if (sizeof(SensorRecord) != 56U) {
		return false;
	}

	flash_next_address = FLASH_STORAGE_START;
	records_consumed = 0;

	for (address = FLASH_STORAGE_START; address < FLASH_STORAGE_END; address +=
	FLASH_RECORD_SIZE)
	{
		slot_erased = true;

		/* Check all 64 bytes of this slot */
		for (slot = 0; slot < 8U; slot++) {
			volatile const uint64_t *word = (volatile const uint64_t*) (address
					+ (slot * 8U));

			if (*word != 0xFFFFFFFFFFFFFFFFULL) {
				slot_erased = false;
				break;
			}
		}

		/* Count records with a valid marker */
		volatile const uint64_t *marker = (volatile const uint64_t*) (address
				+ 56U);

		if (*marker == FLASH_RECORD_MAGIC) {
			records_consumed++;
		}

		/* Remember the position after the last used slot */
		if (!slot_erased) {
			flash_next_address = address + FLASH_RECORD_SIZE;
		}
	}

	/* Determine whether any writable slots remain */
	flash_storage_full = (flash_next_address
			> (FLASH_STORAGE_END - FLASH_RECORD_SIZE));

	flash_storage_ready = true;

	return true;
}

/* Write one SensorRecord to internal Flash */
static bool FlashStorage_Write(const SensorRecord *record) {
	uint32_t address;
	uint32_t i;
	uint64_t word;
	HAL_StatusTypeDef status;

	if (!flash_storage_ready || record == NULL) {
		return false;
	}

	/* Stop if all available slots have been used */
	if (flash_next_address > (FLASH_STORAGE_END - FLASH_RECORD_SIZE)) {
		return false;
	}

	address = flash_next_address;

	/* Reserve this slot so it will not be reused after a failed write */
	flash_next_address += FLASH_RECORD_SIZE;

	/* Verify that the entire slot is erased */
	for (i = 0; i < 8U; i++) {
		volatile const uint64_t *check = (volatile const uint64_t*) (address
				+ (i * 8U));

		if (*check != 0xFFFFFFFFFFFFFFFFULL) {
			return false;
		}
	}

	/* Unlock Flash */
	if (HAL_FLASH_Unlock() != HAL_OK) {
		return false;
	}

	/* Write the seven 64-bit portions of SensorRecord */
	for (i = 0; i < 7U; i++) {
		memcpy(&word, ((const uint8_t*) record) + (i * 8U), 8U);

		status = HAL_FLASH_Program(
		FLASH_TYPEPROGRAM_DOUBLEWORD, address + (i * 8U), word);

		if (status != HAL_OK) {
			HAL_FLASH_Lock();
			return false;
		}
	}

	/* Write validity marker LAST */
	status = HAL_FLASH_Program(
	FLASH_TYPEPROGRAM_DOUBLEWORD, address + 56U,
	FLASH_RECORD_MAGIC);

	HAL_FLASH_Lock();

	if (status != HAL_OK) {
		return false;
	}

	/* Verify the saved data */
	if (memcmp((const void*) address, record, sizeof(SensorRecord)) != 0) {
		return false;
	}

	volatile const uint64_t *saved_marker = (volatile const uint64_t*) (address
			+ 56U);

	if (*saved_marker != FLASH_RECORD_MAGIC) {
		return false;
	}

	return true;
}

/* Erase only the reserved 64 KB Flash storage region */
static bool FlashStorage_Clear(void) {
	FLASH_EraseInitTypeDef erase_config = { 0 };
	uint32_t page_error = 0xFFFFFFFFU;
	HAL_StatusTypeDef erase_status;

	/* Prevent new records from being accepted during the erase */
	flash_clear_in_progress = true;
	flash_generation++;

	/* Pause telemetry so it cannot continue producing records */
	if (telemetryTaskHandle != NULL) {
		vTaskSuspend(telemetryTaskHandle);
	}

	/*
	 * Wait for any current Flash operation to finish.
	 * StorageTask is not suspended; it will wait for this mutex.
	 */
	if (xSemaphoreTake(flashLock, portMAX_DELAY) != pdTRUE) {
		flash_clear_in_progress = false;

		if (telemetryTaskHandle != NULL) {
			vTaskResume(telemetryTaskHandle);
		}

		return false;
	}

	/* Configure erase for the reserved 16 pages in Bank 2 */
	erase_config.TypeErase = FLASH_TYPEERASE_PAGES;
	erase_config.Banks = FLASH_STORAGE_BANK;
	erase_config.Page = FLASH_STORAGE_START_PAGE;
	erase_config.NbPages = FLASH_STORAGE_PAGE_COUNT;

	/* Unlock internal Flash */
	if (HAL_FLASH_Unlock() != HAL_OK) {
		xSemaphoreGive(flashLock);

		flash_clear_in_progress = false;

		if (telemetryTaskHandle != NULL) {
			vTaskResume(telemetryTaskHandle);
		}

		return false;
	}

	/* Erase the reserved storage region */
	erase_status = HAL_FLASHEx_Erase(&erase_config, &page_error);

	/* Always lock Flash again */
	HAL_FLASH_Lock();

	if (erase_status == HAL_OK) {
		/* Remove records waiting in the storage queue */
		xQueueReset(storage_queue);

		/* Reset the next write position */
		flash_next_address = FLASH_STORAGE_START;

		/* Reset storage counters */
		taskENTER_CRITICAL();

		records_consumed = 0;
		flash_write_failures = 0;
		flash_full_drops = 0;

		taskEXIT_CRITICAL();

		/* Storage is now empty and ready for new records */
		flash_storage_full = false;
		flash_storage_ready = true;
	} else {
		/*
		 * Erase failed. Scan Flash again because some pages
		 * may already have been erased successfully.
		 */
		FlashStorage_Init();
	}

	xSemaphoreGive(flashLock);

	/* Allow StorageTask to resume normal operation */
	flash_clear_in_progress = false;

	if (telemetryTaskHandle != NULL) {
		vTaskResume(telemetryTaskHandle);
	}

	return erase_status == HAL_OK;
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */

int main(void) {
	/* Initialize HAL */
	HAL_Init();

	/* Configure system clocks */
	SystemClock_Config();
	PeriphCommonClock_Config();

	/* Initialize board peripherals */
	MX_GPIO_Init();
	MX_ADC1_Init();
	MX_DFSDM1_Init();
	MX_I2C1_Init();
	MX_I2C2_Init();
	MX_OCTOSPI1_Init();
	MX_SPI1_Init();
	MX_SPI3_Init();
	MX_UART4_Init();
	MX_USART1_UART_Init();
	MX_USART2_UART_Init();
	MX_USART3_UART_Init();
	MX_USB_OTG_FS_USB_Init();

	/* Initialize pressure sensor */
	while (BSP_PSENSOR_Init() != PSENSOR_OK) {
		/* Wait until pressure sensor initializes */
	}

	/* Initialize temperature sensor */
	while (BSP_TSENSOR_Init() != TSENSOR_OK) {
		/* Wait until temperature sensor initializes */
	}

	/* Create UART mutex */
	uartLock = xSemaphoreCreateMutex();

	/* Create mutex to protect internal Flash access */
	flashLock = xSemaphoreCreateMutex();

	if (flashLock == NULL) {
		char error[] = "ERROR: Flash mutex creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	if (uartLock == NULL) {
		char error[] = "ERROR: UART mutex creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Create queue for complete sensor records */
	storage_queue = xQueueCreate(32, sizeof(SensorRecord));

	if (storage_queue == NULL) {
		char error[] = "ERROR: Storage queue creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Create queue for the most recent IMU sample */
	latest_sample = xQueueCreate(1, sizeof(ImuSample));

	if (latest_sample == NULL) {
		char error[] = "ERROR: Latest sample queue creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Initialize internal Flash storage */
	if (!FlashStorage_Init()) {
		Error_Handler();
	}

	/* Create IMU collection task */
	if (xTaskCreate(collect, "IMU", 256,
	NULL, tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
		char error[] = "ERROR: IMU task creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Create telemetry output task */
	if (xTaskCreate(TelemetryRead, "Telemetry", 768,
	NULL, tskIDLE_PRIORITY + 1, &telemetryTaskHandle) != pdPASS) {
		char error[] = "ERROR: Telemetry task creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Create Flash storage task */
	if (xTaskCreate(StorageTask, "Storage", 256,
	NULL, tskIDLE_PRIORITY + 1, &storageTaskHandle) != pdPASS) {

		char error[] = "ERROR: Storage task creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Create command task for Flash retrieval */
	if (xTaskCreate(CommandTask, "Commands", 512,
	NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {

		char error[] = "ERROR: Command task creation failed\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t*) error, strlen(error), 1000);
		Error_Handler();
	}

	/* Start FreeRTOS scheduler */
	vTaskStartScheduler();

	/* Reaching this point means the scheduler failed to start */
	char debugMsg5[] = "ERROR: Scheduler returned\r\n";
	HAL_UART_Transmit(&huart1, (uint8_t*) debugMsg5, strlen(debugMsg5), 1000);

	Error_Handler();

	while (1) {
	}
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure LSE Drive Capability
	 */
	HAL_PWR_EnableBkUpAccess();
	__HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE
			| RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.LSEState = RCC_LSE_ON;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 60;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
		Error_Handler();
	}

	/** Enable MSI Auto calibration
	 */
	HAL_RCCEx_EnableMSIPLLMode();
}

/**
 * @brief Peripherals Common Clock Configuration
 * @retval None
 */
void PeriphCommonClock_Config(void) {
	RCC_PeriphCLKInitTypeDef PeriphClkInit = { 0 };

	/** Initializes the peripherals clock
	 */
	PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_ADC;
	PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
	PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLLSAI1;
	PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
	PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
	PeriphClkInit.PLLSAI1.PLLSAI1N = 24;
	PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV2;
	PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
	PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
	PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_48M2CLK
			| RCC_PLLSAI1_ADC1CLK;
	if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void) {

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = { 0 };

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Common config
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	hadc1.Init.LowPowerAutoWait = DISABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.NbrOfConversion = 1;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc1.Init.DMAContinuousRequests = DISABLE;
	hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
	hadc1.Init.OversamplingMode = DISABLE;
	if (HAL_ADC_Init(&hadc1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_1;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
	sConfig.SingleDiff = ADC_SINGLE_ENDED;
	sConfig.OffsetNumber = ADC_OFFSET_NONE;
	sConfig.Offset = 0;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

}

/**
 * @brief DFSDM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_DFSDM1_Init(void) {

	/* USER CODE BEGIN DFSDM1_Init 0 */

	/* USER CODE END DFSDM1_Init 0 */

	/* USER CODE BEGIN DFSDM1_Init 1 */

	/* USER CODE END DFSDM1_Init 1 */
	hdfsdm1_channel2.Instance = DFSDM1_Channel2;
	hdfsdm1_channel2.Init.OutputClock.Activation = ENABLE;
	hdfsdm1_channel2.Init.OutputClock.Selection =
	DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
	hdfsdm1_channel2.Init.OutputClock.Divider = 2;
	hdfsdm1_channel2.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
	hdfsdm1_channel2.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
	hdfsdm1_channel2.Init.Input.Pins = DFSDM_CHANNEL_SAME_CHANNEL_PINS;
	hdfsdm1_channel2.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
	hdfsdm1_channel2.Init.SerialInterface.SpiClock =
	DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
	hdfsdm1_channel2.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
	hdfsdm1_channel2.Init.Awd.Oversampling = 1;
	hdfsdm1_channel2.Init.Offset = 0;
	hdfsdm1_channel2.Init.RightBitShift = 0x00;
	if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN DFSDM1_Init 2 */

	/* USER CODE END DFSDM1_Init 2 */

}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void) {

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.Timing = 0x307075B1;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Analogue filter
	 */
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure Digital filter
	 */
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

}

/**
 * @brief I2C2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C2_Init(void) {

	/* USER CODE BEGIN I2C2_Init 0 */

	/* USER CODE END I2C2_Init 0 */

	/* USER CODE BEGIN I2C2_Init 1 */

	/* USER CODE END I2C2_Init 1 */
	hi2c2.Instance = I2C2;
	hi2c2.Init.Timing = 0x307075B1;
	hi2c2.Init.OwnAddress1 = 0;
	hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c2.Init.OwnAddress2 = 0;
	hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Analogue filter
	 */
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure Digital filter
	 */
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C2_Init 2 */

	/* USER CODE END I2C2_Init 2 */

}

/**
 * @brief OCTOSPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_OCTOSPI1_Init(void) {

	/* USER CODE BEGIN OCTOSPI1_Init 0 */

	/* USER CODE END OCTOSPI1_Init 0 */

	OSPIM_CfgTypeDef OSPIM_Cfg_Struct = { 0 };

	/* USER CODE BEGIN OCTOSPI1_Init 1 */

	/* USER CODE END OCTOSPI1_Init 1 */
	/* OCTOSPI1 parameter configuration*/
	hospi1.Instance = OCTOSPI1;
	hospi1.Init.FifoThreshold = 1;
	hospi1.Init.DualQuad = HAL_OSPI_DUALQUAD_DISABLE;
	hospi1.Init.MemoryType = HAL_OSPI_MEMTYPE_MACRONIX;
	hospi1.Init.DeviceSize = 32;
	hospi1.Init.ChipSelectHighTime = 1;
	hospi1.Init.FreeRunningClock = HAL_OSPI_FREERUNCLK_DISABLE;
	hospi1.Init.ClockMode = HAL_OSPI_CLOCK_MODE_0;
	hospi1.Init.ClockPrescaler = 1;
	hospi1.Init.SampleShifting = HAL_OSPI_SAMPLE_SHIFTING_NONE;
	hospi1.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE;
	hospi1.Init.ChipSelectBoundary = 0;
	hospi1.Init.DelayBlockBypass = HAL_OSPI_DELAY_BLOCK_BYPASSED;
	if (HAL_OSPI_Init(&hospi1) != HAL_OK) {
		Error_Handler();
	}
	OSPIM_Cfg_Struct.ClkPort = 1;
	OSPIM_Cfg_Struct.NCSPort = 1;
	OSPIM_Cfg_Struct.IOLowPort = HAL_OSPIM_IOPORT_1_LOW;
	if (HAL_OSPIM_Config(&hospi1, &OSPIM_Cfg_Struct,
	HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN OCTOSPI1_Init 2 */

	/* USER CODE END OCTOSPI1_Init 2 */

}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void) {

	/* USER CODE BEGIN SPI1_Init 0 */

	/* USER CODE END SPI1_Init 0 */

	/* USER CODE BEGIN SPI1_Init 1 */

	/* USER CODE END SPI1_Init 1 */
	/* SPI1 parameter configuration*/
	hspi1.Instance = SPI1;
	hspi1.Init.Mode = SPI_MODE_MASTER;
	hspi1.Init.Direction = SPI_DIRECTION_2LINES;
	hspi1.Init.DataSize = SPI_DATASIZE_4BIT;
	hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
	hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
	hspi1.Init.NSS = SPI_NSS_SOFT;
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
	hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi1.Init.CRCPolynomial = 7;
	hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
	hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
	if (HAL_SPI_Init(&hspi1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN SPI1_Init 2 */

	/* USER CODE END SPI1_Init 2 */

}

/**
 * @brief SPI3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI3_Init(void) {

	/* USER CODE BEGIN SPI3_Init 0 */

	/* USER CODE END SPI3_Init 0 */

	/* USER CODE BEGIN SPI3_Init 1 */

	/* USER CODE END SPI3_Init 1 */
	/* SPI3 parameter configuration*/
	hspi3.Instance = SPI3;
	hspi3.Init.Mode = SPI_MODE_MASTER;
	hspi3.Init.Direction = SPI_DIRECTION_2LINES;
	hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
	hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
	hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
	hspi3.Init.NSS = SPI_NSS_SOFT;
	hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
	hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi3.Init.CRCPolynomial = 7;
	hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
	hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
	if (HAL_SPI_Init(&hspi3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN SPI3_Init 2 */

	/* USER CODE END SPI3_Init 2 */

}

/**
 * @brief UART4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_UART4_Init(void) {

	/* USER CODE BEGIN UART4_Init 0 */

	/* USER CODE END UART4_Init 0 */

	/* USER CODE BEGIN UART4_Init 1 */

	/* USER CODE END UART4_Init 1 */
	huart4.Instance = UART4;
	huart4.Init.BaudRate = 115200;
	huart4.Init.WordLength = UART_WORDLENGTH_8B;
	huart4.Init.StopBits = UART_STOPBITS_1;
	huart4.Init.Parity = UART_PARITY_NONE;
	huart4.Init.Mode = UART_MODE_TX_RX;
	huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart4.Init.OverSampling = UART_OVERSAMPLING_16;
	huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart4) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN UART4_Init 2 */

	/* USER CODE END UART4_Init 2 */

}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void) {

	/* USER CODE BEGIN USART1_Init 0 */

	/* USER CODE END USART1_Init 0 */

	/* USER CODE BEGIN USART1_Init 1 */

	/* USER CODE END USART1_Init 1 */
	huart1.Instance = USART1;
	huart1.Init.BaudRate = 115200;
	huart1.Init.WordLength = UART_WORDLENGTH_8B;
	huart1.Init.StopBits = UART_STOPBITS_1;
	huart1.Init.Parity = UART_PARITY_NONE;
	huart1.Init.Mode = UART_MODE_TX_RX;
	huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart1.Init.OverSampling = UART_OVERSAMPLING_16;
	huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart1) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART1_Init 2 */

	/* USER CODE END USART1_Init 2 */

}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

	/* USER CODE BEGIN USART2_Init 0 */

	/* USER CODE END USART2_Init 0 */

	/* USER CODE BEGIN USART2_Init 1 */

	/* USER CODE END USART2_Init 1 */
	huart2.Instance = USART2;
	huart2.Init.BaudRate = 115200;
	huart2.Init.WordLength = UART_WORDLENGTH_8B;
	huart2.Init.StopBits = UART_STOPBITS_1;
	huart2.Init.Parity = UART_PARITY_NONE;
	huart2.Init.Mode = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl = UART_HWCONTROL_RTS_CTS;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART3_UART_Init(void) {

	/* USER CODE BEGIN USART3_Init 0 */

	/* USER CODE END USART3_Init 0 */

	/* USER CODE BEGIN USART3_Init 1 */

	/* USER CODE END USART3_Init 1 */
	huart3.Instance = USART3;
	huart3.Init.BaudRate = 115200;
	huart3.Init.WordLength = UART_WORDLENGTH_8B;
	huart3.Init.StopBits = UART_STOPBITS_1;
	huart3.Init.Parity = UART_PARITY_NONE;
	huart3.Init.Mode = UART_MODE_TX_RX;
	huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart3.Init.OverSampling = UART_OVERSAMPLING_16;
	huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart3) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART3_Init 2 */

	/* USER CODE END USART3_Init 2 */

}

/**
 * @brief USB_OTG_FS Initialization Function
 * @param None
 * @retval None
 */
static void MX_USB_OTG_FS_USB_Init(void) {

	/* USER CODE BEGIN USB_OTG_FS_Init 0 */

	/* USER CODE END USB_OTG_FS_Init 0 */

	/* USER CODE BEGIN USB_OTG_FS_Init 1 */

	/* USER CODE END USB_OTG_FS_Init 1 */
	/* USER CODE BEGIN USB_OTG_FS_Init 2 */

	/* USER CODE END USB_OTG_FS_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */
	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOE_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOE,
	ST25DV04K_RF_DISABLE_Pin | ISM43362_RST_Pin | ISM43362_SPI3_CSN_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOA,
	ARD_D10_Pin | ARD_D4_Pin | ARD_D7_Pin | SPBTLE_RF_RST_Pin | ARD_D9_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOB,
			ARD_D8_Pin | ISM43362_BOOT0_Pin | ISM43362_WAKEUP_Pin | LED2_Pin
					| SPSGRF_915_SDN_Pin | ARD_D5_Pin | SPSGRF_915_SPI3_CSN_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOD,
			SPBTLE_RF_SPI3_CSN_Pin | PMOD_RESET_Pin | PMOD_SPI2_SCK_Pin
					| STSAFE_A110_RESET_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin | LED3_WIFI__LED4_BLE_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pins : ST25DV04K_RF_DISABLE_Pin ISM43362_RST_Pin ISM43362_SPI3_CSN_Pin */
	GPIO_InitStruct.Pin = ST25DV04K_RF_DISABLE_Pin | ISM43362_RST_Pin
			| ISM43362_SPI3_CSN_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

	/*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin ST25DV04K_GPO_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin
	 ISM43362_DRDY_EXTI1_Pin */
	GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin | ST25DV04K_GPO_Pin
			| SPSGRF_915_GPIO3_EXTI5_Pin | SPBTLE_RF_IRQ_EXTI6_Pin
			| ISM43362_DRDY_EXTI1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

	/*Configure GPIO pins : BUTTON_EXTI13_Pin VL53L0X_GPIO1_EXTI7_Pin LSM3MDL_DRDY_EXTI8_Pin */
	GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin | VL53L0X_GPIO1_EXTI7_Pin
			| LSM3MDL_DRDY_EXTI8_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pins : ARD_D10_Pin ARD_D4_Pin ARD_D7_Pin SPBTLE_RF_RST_Pin
	 ARD_D9_Pin */
	GPIO_InitStruct.Pin = ARD_D10_Pin | ARD_D4_Pin | ARD_D7_Pin
			| SPBTLE_RF_RST_Pin | ARD_D9_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : ARD_D3_Pin */
	GPIO_InitStruct.Pin = ARD_D3_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(ARD_D3_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : ARD_D6_Pin */
	GPIO_InitStruct.Pin = ARD_D6_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
	HAL_GPIO_Init(ARD_D6_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin LED2_Pin
	 SPSGRF_915_SDN_Pin ARD_D5_Pin SPSGRF_915_SPI3_CSN_Pin */
	GPIO_InitStruct.Pin = ARD_D8_Pin | ISM43362_BOOT0_Pin | ISM43362_WAKEUP_Pin
			| LED2_Pin | SPSGRF_915_SDN_Pin | ARD_D5_Pin
			| SPSGRF_915_SPI3_CSN_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI10_Pin LSM6DSL_INT1_EXTI11_Pin USB_OTG_FS_PWR_EN_Pin ARD_D2_Pin
	 HTS221_DRDY_EXTI15_Pin PMOD_IRQ_EXTI2_Pin */
	GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI10_Pin | LSM6DSL_INT1_EXTI11_Pin
			| USB_OTG_FS_PWR_EN_Pin | ARD_D2_Pin | HTS221_DRDY_EXTI15_Pin
			| PMOD_IRQ_EXTI2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

	/*Configure GPIO pins : SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin PMOD_SPI2_SCK_Pin STSAFE_A110_RESET_Pin */
	GPIO_InitStruct.Pin = SPBTLE_RF_SPI3_CSN_Pin | PMOD_RESET_Pin
			| PMOD_SPI2_SCK_Pin | STSAFE_A110_RESET_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

	/*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
	GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin | LED3_WIFI__LED4_BLE_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pin : USB_OTG_FS_VBUS_Pin */
	GPIO_InitStruct.Pin = USB_OTG_FS_VBUS_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(USB_OTG_FS_VBUS_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : USB_OTG_FS_ID_Pin USB_OTG_FS_DM_Pin USB_OTG_FS_DP_Pin */
	GPIO_InitStruct.Pin = USB_OTG_FS_ID_Pin | USB_OTG_FS_DM_Pin
			| USB_OTG_FS_DP_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/* EXTI interrupt init*/
	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

	HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

	/* USER CODE BEGIN MX_GPIO_Init_2 */
	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Read and display temperature, altitude, acceleration, and gyroscope.
 *
 * Telemetry is transmitted through USART1 in this order:
 * 1. Temperature
 * 2. Altitude
 * 3. Acceleration and gyroscope
 *
 * Output is refreshed every 200 ms (5 Hz).
 */

/* Send text to Tera Term using the UART mutex */
static void CommandSendText(const char *text) {
	if (xSemaphoreTake(uartLock, portMAX_DELAY) == pdTRUE) {
		HAL_UART_Transmit(&huart1, (uint8_t*) text, strlen(text), 1000);

		xSemaphoreGive(uartLock);
	}
}

/* Display the main command menu */
static void CommandShowMenu(void) {
	const char menu[] = "\r\n"
			"=================================\r\n"
			"       SENSOR DATA LOGGER MENU\r\n"
			"=================================\r\n"
			"LIVE      - Show current sensor data\r\n"
			"MENU      - Return to this menu\r\n"
			"READ      - Read saved Flash records\r\n"
			"COUNT     - Show total Flash records\r\n"
			"LIVECOUNT - Show current session count\r\n"
			"STATUS    - Show Flash storage status\r\n"
			"CLEAR     - Request Flash storage erase\r\n"
			"ERASE     - Confirm pending erase request\r\n"
			"CANCEL    - Cancel pending erase request\r\n"
			"=================================\r\n"
			"> ";

	CommandSendText(menu);
}

/* Receive commands from Tera Term */
static void CommandTask(void *argument) {
	uint8_t received_char;
	char command[20];
	uint32_t index = 0;
	char message[256];
	bool clear_confirmation_pending = false;

	/* Start in menu mode */
	live_mode = false;
	command_input_active = false;

	CommandShowMenu();

	while (1) {
		if (HAL_UART_Receive(&huart1, &received_char, 1, 100) == HAL_OK) {
			/* Pause live output while the user enters a command */
			command_input_active = true;

			/* Process command when Enter is pressed */
			if (received_char == '\r' || received_char == '\n') {
				if (index == 0) {
					command_input_active = false;
					continue;
				}

				command[index] = '\0';
				index = 0;

				/* CLEAR: Request confirmation before erasing Flash */
				if (strcmp(command, "CLEAR") == 0) {
					clear_confirmation_pending = true;

					CommandSendText(
							"\r\nWARNING: This will erase ALL stored sensor records.\r\n"
									"This operation cannot be undone.\r\n"
									"Type ERASE to confirm, or CANCEL to abort.\r\n"
									"> ");
				}

				/* ERASE: Perform the confirmed Flash erase */
				else if (strcmp(command, "ERASE") == 0) {
					if (clear_confirmation_pending) {
						clear_confirmation_pending = false;

						CommandSendText(
								"\r\nErasing reserved Flash storage...\r\n");

						if (FlashStorage_Clear()) {
							CommandSendText(
									"\r\nFlash storage successfully cleared.\r\n"
											"Stored records: 0\r\n"
											"Available slots: 1024\r\n");
						} else {
							CommandSendText("\r\nERROR: Flash erase failed.\r\n"
									"Storage was rescanned. Check STATUS.\r\n");
						}
						if (!live_mode) {
							CommandShowMenu();
						} else {
							CommandSendText(
									"\r\nLive monitoring will resume.\r\n");
						}
					} else {
						CommandSendText(
								"\r\nNo pending CLEAR request. Enter CLEAR first.\r\n");
					}
				}

				/* CANCEL: Abort a pending erase */
				else if (strcmp(command, "CANCEL") == 0) {
					if (clear_confirmation_pending) {
						clear_confirmation_pending = false;

						CommandSendText(
								"\r\nFlash erase cancelled. Existing records preserved.\r\n");
					} else {
						CommandSendText("\r\nNo pending erase request.\r\n");
					}

					if (!live_mode) {
						CommandShowMenu();
					} else {
						CommandSendText("\r\nLive monitoring will resume.\r\n");
					}
				}

				/* LIVE: Enable continuous sensor output */
				else if (strcmp(command, "LIVE") == 0) {
					live_mode = true;

					CommandSendText("\r\nLive monitoring enabled.\r\n"
							"Type MENU and press Enter to return.\r\n");
				}

				/* MENU: Stop live output and display menu */
				else if (strcmp(command, "MENU") == 0) {
					live_mode = false;

					CommandSendText("\r\nReturning to command menu...\r\n");

					CommandShowMenu();
				}

				/* READ: Display previously saved Flash records */
				else if (strcmp(command, "READ") == 0) {
					live_mode = false;

					CommandSendText("\r\nReading saved Flash records...\r\n");

					FlashReader_ReadAll(&huart1, uartLock, flashLock);

					CommandShowMenu();
				}

				/* COUNT: Display total records saved in Flash */
				else if (strcmp(command, "COUNT") == 0) {
					uint32_t count = FlashReader_Count(flashLock);

					snprintf(message, sizeof(message),
							"\r\nStored Flash records: %lu\r\n",
							(unsigned long) count);

					CommandSendText(message);

					if (!live_mode) {
						CommandShowMenu();
					} else {
						CommandSendText("\r\nLive monitoring will resume.\r\n");
					}
				}

				/* LIVECOUNT: Display current session statistics */
				else if (strcmp(command, "LIVECOUNT") == 0) {
					uint32_t generated = sensor_record_sequence;
					uint32_t dropped = Sensor_StorageDrops();
					uint32_t stored = FlashReader_Count(flashLock);
					uint32_t write_failures;
					uint32_t full_drops;

					taskENTER_CRITICAL();
					write_failures = flash_write_failures;
					full_drops = flash_full_drops;
					taskEXIT_CRITICAL();

					snprintf(message, sizeof(message),
							"\r\n===== SENSOR SESSION COUNT =====\r\n"
									"Records generated this session: %lu\r\n"
									"Records dropped from queue: %lu\r\n"
									"Flash write failures: %lu\r\n"
									"Records discarded (Flash full): %lu\r\n"
									"Total records stored in Flash: %lu\r\n"
									"================================\r\n",
							(unsigned long) generated, (unsigned long) dropped,
							(unsigned long) write_failures,
							(unsigned long) full_drops, (unsigned long) stored);

					CommandSendText(message);

					if (!live_mode) {
						CommandShowMenu();
					} else {
						CommandSendText("\r\nLive monitoring will resume.\r\n");
					}
				}

				/* STATUS: Display Flash storage information */
				else if (strcmp(command, "STATUS") == 0) {
					uint32_t write_failures;
					uint32_t full_drops;
					bool is_full;

					FlashReader_PrintStatus(&huart1, uartLock, flashLock);

					taskENTER_CRITICAL();
					write_failures = flash_write_failures;
					full_drops = flash_full_drops;
					is_full = flash_storage_full;
					taskEXIT_CRITICAL();

					snprintf(message, sizeof(message), "Storage state: %s\r\n"
							"Flash write failures: %lu\r\n"
							"Records discarded (Flash full): %lu\r\n",
							is_full ? "FULL" : "AVAILABLE",
							(unsigned long) write_failures,
							(unsigned long) full_drops);

					CommandSendText(message);

					if (!live_mode) {
						CommandShowMenu();
					} else {
						CommandSendText("\r\nLive monitoring will resume.\r\n");
					}
				}

				/* Unknown command */
				else {
					snprintf(message, sizeof(message),
							"\r\nUnknown command: %s\r\n", command);

					CommandSendText(message);

					if (!live_mode) {
						CommandShowMenu();
					} else {
						CommandSendText("\r\nLive monitoring will resume.\r\n");
					}
				}

				/* Allow telemetry again if LIVE mode is active */
				command_input_active = false;
			}

			/* Backspace support */
			else if (received_char == '\b' || received_char == 127) {
				if (index > 0) {
					index--;

					CommandSendText("\b \b");
				}
			}

			/* Store and echo typed characters */
			else if (isprint((unsigned char )received_char)
					&& index < sizeof(command) - 1) {
				command[index++] = (char) toupper(
						(unsigned char )received_char);

				HAL_UART_Transmit(&huart1, (uint8_t*) &command[index - 1], 1,
						1000);
			}
		}
	}
}

static void TelemetryRead(void *parameter) {
	char tempReading[100];
	char altitudeReading[100];
	char accelReading[200];

	float sea_level_pressure = 1024.0f;
	float altitude_offset_calibration = 0.0f;

	int alt_cal_flag = 0;
	int calibrated = 0;
	float altitude_val = 0.0f;

	TickType_t next_print = xTaskGetTickCount();
	TickType_t next_storage = xTaskGetTickCount();

	const TickType_t print_interval = pdMS_TO_TICKS(200); // Rate of printing data
	const TickType_t storage_interval = pdMS_TO_TICKS(1000); // Rate of storing data to flash memory

	ImuSample sample;

	while (1) {
		/*=====================================
		 * 1. TEMPERATURE
		 *=====================================*/

		float tempValue = BSP_TSENSOR_ReadTemp();

		int tempValueInt = (int) tempValue;

		float tempValueFraction = tempValue - tempValueInt;

		int tempValueFrac2digits = (int) truncf(tempValueFraction * 100);

		snprintf(tempReading, sizeof(tempReading), "Temp= %1d.%02d C\r\n",
				tempValueInt, tempValueFrac2digits);

		/*=====================================
		 * 2. ALTITUDE
		 *=====================================*/

		float pressure_hpa_val = BSP_PSENSOR_ReadPressure();

		/* Convert atmospheric pressure into altitude */
		float raw_altitude = 44330.0f
				* (1.0f
						- powf(pressure_hpa_val / sea_level_pressure,
								1.0f / 5.255f));

		/* Calibrate using the first 100 altitude readings */
		if (alt_cal_flag < 100) {
			altitude_offset_calibration += raw_altitude;
			alt_cal_flag++;

			if (alt_cal_flag == 100) {
				altitude_offset_calibration /= 100.0f;
				calibrated = 1;
			}
		}

		/* Display altitude relative to the calibration value */
		if (calibrated) {
			altitude_val = raw_altitude - altitude_offset_calibration;

			long cm = lroundf(fabsf(altitude_val) * 100.0f);

			const char *sign = (altitude_val < 0.0f && cm != 0) ? "-" : "";

			snprintf(altitudeReading, sizeof(altitudeReading),
					"Altitude= %s%ld.%02ld m\r\n", sign, cm / 100, cm % 100);
		} else {
			snprintf(altitudeReading, sizeof(altitudeReading),
					"Altitude= Calibrating...\r\n");
		}

		/*=====================================
		 * 3. ACCELERATION / GYROSCOPE
		 *=====================================*/

		/* Get the most recent IMU reading */
		bool imu_valid = Imu_GetLatest(&sample);

		if (imu_valid) {
			snprintf(accelReading, sizeof(accelReading),

			"G-force: %.2f g | "
					"Accel (g): X=%.2f Y=%.2f Z=%.2f | "
					"Gyro (deg/s): X=%.1f Y=%.1f Z=%.1f | "
					"Storage drops=%lu | "
					"Flash records=%lu\r\n",

			sample.magnitude_g,

			sample.accel_g[0], sample.accel_g[1], sample.accel_g[2],

			sample.angular_dps[0], sample.angular_dps[1], sample.angular_dps[2],

			(unsigned long) Sensor_StorageDrops(),
					(unsigned long) Sensor_RecordsConsumed());
		} else {
			strcpy(accelReading, "Waiting for LSM6DSL data\r\n");
		}

		/*=====================================
		 * 4. CREATE COMPLETE SENSOR RECORD
		 *=====================================*/

		SensorRecord record = { 0 };

		/* Assign sequence number and timestamp */
		record.sequence = ++sensor_record_sequence;
		record.timestamp_ms = HAL_GetTick();
		/* Tag this record with the current Flash storage generation */
		record.reserved = flash_generation;

		/* Store temperature and pressure */
		record.temperature_c = tempValue;
		record.pressure_hpa = pressure_hpa_val;

		/* Store altitude after calibration */
		record.altitude_m = altitude_val;

		if (calibrated) {
			record.status_flags |= SENSOR_FLAG_ALTITUDE_VALID;
		}

		/* Include the latest accelerometer and gyroscope readings */
		if (imu_valid) {
			for (int axis = 0; axis < 3; axis++) {
				record.accel_g[axis] = sample.accel_g[axis];
				record.angular_dps[axis] = sample.angular_dps[axis];
			}

			record.magnitude_g = sample.magnitude_g;
		}

		/* Save a complete sensor record once per storage interval */
		if ((int32_t) (xTaskGetTickCount() - next_storage) >= 0) {

			if (xQueueSend(storage_queue, &record, 0) != pdPASS) {
				taskENTER_CRITICAL();
				storage_drops++;
				taskEXIT_CRITICAL();
			}

			next_storage += storage_interval;
		}

		/*=====================================
		 * 5. TRANSMIT SENSOR DATA
		 *=====================================*/

		/* Only display live telemetry when command mode is inactive */
		if (live_mode && !command_input_active) {
			if (xSemaphoreTake(uartLock, portMAX_DELAY) == pdTRUE) {
				/* Temperature */
				HAL_UART_Transmit(&huart1, (uint8_t*) tempReading,
						strlen(tempReading), 1000);

				/* Altitude */
				HAL_UART_Transmit(&huart1, (uint8_t*) altitudeReading,
						strlen(altitudeReading), 1000);

				/* Acceleration and gyroscope */
				HAL_UART_Transmit(&huart1, (uint8_t*) accelReading,
						strlen(accelReading), 1000);

				xSemaphoreGive(uartLock);
			}
		}

		/* Maintain a consistent 5 Hz telemetry output rate */
		vTaskDelayUntil(&next_print, print_interval);
	}
}

/**
 * @brief Read acceleration and angular velocity from the IMU.
 *
 * Converts:
 * - Acceleration from mg to g.
 * - Angular velocity from mdps to degrees per second.
 *
 * Calculates the total acceleration magnitude (G-force).
 */
static void read_motion(ImuSample *sample) {
	int16_t accel_mg[3];
	float gyro_mdps[3];

	/* Read accelerometer and gyroscope */
	BSP_ACCELERO_AccGetXYZ(accel_mg);
	BSP_GYRO_GetXYZ(gyro_mdps);

	float sum_squares = 0.0f;

	/* Convert sensor readings and calculate total G-force */
	for (int axis = 0; axis < 3; axis++) {
		sample->accel_g[axis] = accel_mg[axis] / 1000.0f;

		sample->angular_dps[axis] = gyro_mdps[axis] / 1000.0f;

		sum_squares += sample->accel_g[axis] * sample->accel_g[axis];
	}

	/* Calculate acceleration magnitude */
	sample->magnitude_g = sqrtf(sum_squares);

	/* Record sample timestamp and sequence number */
	sample->timestamp_ms = HAL_GetTick();

	sample->sequence++;
}

/**
 * @brief Continuously collect accelerometer and gyroscope readings.
 *
 * Runs at 10 Hz (every 100 ms).
 * Sends each sample to latest_sample for telemetry.
 *
 * Complete sensor records are assembled by TelemetryRead
 * and sent separately to storage_queue.
 */
static void collect(void *argument) {
	ImuSample sample = { 0 };

	/* Initialize accelerometer and gyroscope */
	int accel_status = BSP_ACCELERO_Init();
	int gyro_status = BSP_GYRO_Init();

	/* Allow sensors to initialize */
	vTaskDelay(pdMS_TO_TICKS(100));

	while (1) {
		if (accel_status == ACCELERO_OK && gyro_status == GYRO_OK) {
			/* Read a new IMU sample */
			read_motion(&sample);

			/* Update the latest sample for telemetry */
			xQueueOverwrite(latest_sample, &sample);

		}

		/* Collect data every 100 ms (10 Hz) */
		vTaskDelay(pdMS_TO_TICKS(100));
	}
}

/**
 * @brief Get the most recent IMU sample without removing it.
 */
bool Imu_GetLatest(ImuSample *sample) {
	return sample && xQueuePeek(latest_sample, sample, 0) == pdPASS;
}

/**
 * @brief Return the number of samples dropped from the storage queue.
 */
/**
 * @brief Return the number of complete sensor records
 *        that could not be added to the storage queue.
 */
static uint32_t Sensor_StorageDrops(void) {
	taskENTER_CRITICAL();

	uint32_t drops = storage_drops;

	taskEXIT_CRITICAL();

	return drops;
}

static uint32_t Sensor_RecordsConsumed(void) {
	uint32_t count;

	taskENTER_CRITICAL();
	count = records_consumed;
	taskEXIT_CRITICAL();

	return count;
}

/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM6 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM6) {
		HAL_IncTick();
	}
	/* USER CODE BEGIN Callback 1 */

	/* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
	/* USER CODE END Error_Handler_Debug */
}

static void StorageTask(void *argument) {
	SensorRecord record;

	while (1) {
		if (xQueueReceive(storage_queue, &record, portMAX_DELAY) == pdPASS) {
			if (xSemaphoreTake(flashLock, portMAX_DELAY) == pdTRUE) {
				/* Discard records from before a Flash clear operation */
				if (record.reserved != flash_generation
						|| flash_clear_in_progress) {
					xSemaphoreGive(flashLock);
					continue;
				}

				/* Do not attempt writes if Flash is already full */
				if (flash_storage_full
						|| flash_next_address
								> (FLASH_STORAGE_END - FLASH_RECORD_SIZE)) {
					flash_storage_full = true;

					taskENTER_CRITICAL();
					flash_full_drops++;
					taskEXIT_CRITICAL();
				} else if (FlashStorage_Write(&record)) {
					taskENTER_CRITICAL();
					records_consumed++;
					taskEXIT_CRITICAL();

					/* Check whether the successful write filled the final slot */
					if (flash_next_address
							> (FLASH_STORAGE_END - FLASH_RECORD_SIZE)) {
						flash_storage_full = true;
					}
				} else {
					/* Record could not be programmed or verified */
					taskENTER_CRITICAL();
					flash_write_failures++;
					taskEXIT_CRITICAL();

					if (flash_next_address
							> (FLASH_STORAGE_END - FLASH_RECORD_SIZE)) {
						flash_storage_full = true;
					}
				}

				xSemaphoreGive(flashLock);
			}
		}
	}
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
