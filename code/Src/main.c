/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "spi.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "lcd.h"
#include <stdio.h>
#include "string.h"
#include <math.h>
#include <stdbool.h>

#include "rc522.h"
#include "tm1637.h"
#include "eeprom.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RED_LED_PORT     GPIOC
#define RED_LED_PIN      GPIO_PIN_1
#define BLUE_LED_PORT    GPIOC
#define BLUE_LED_PIN     GPIO_PIN_3
#define WHITE_LED_PORT   GPIOC
#define WHITE_LED_PIN    GPIO_PIN_6
#define YELLOW_LED_PORT  GPIOC
#define YELLOW_LED_PIN   GPIO_PIN_7
#define GREEN_LED_PORT   GPIOC
#define GREEN_LED_PIN    GPIO_PIN_8

#define BAR1_PORT        GPIOB
#define BAR1_PIN         GPIO_PIN_2
#define BAR2_PORT        GPIOB
#define BAR2_PIN         GPIO_PIN_5
#define BAR3_PORT        GPIOB
#define BAR3_PIN         GPIO_PIN_6
#define BAR4_PORT        GPIOB
#define BAR4_PIN         GPIO_PIN_8
#define BAR5_PORT        GPIOB
#define BAR5_PIN         GPIO_PIN_9
#define BAR6_PORT        GPIOB
#define BAR6_PIN         GPIO_PIN_10
#define BAR7_PORT        GPIOB
#define BAR7_PIN         GPIO_PIN_11

#define SWITCH_PORT      GPIOA
#define SWITCH_PIN       GPIO_PIN_15
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern SPI_HandleTypeDef hspi1;
int user = 2;

TaskHandle_t tk1;

//fuel
volatile uint32_t g_adc_raw = 0;       // Raw ADC value (0-4095)
volatile uint8_t g_fuel_percent = 0;  // Calculated fuel level (0-100)
volatile bool g_is_filling = true;  // Switch state

int flag = 0;
int status = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void vRFIDtask(void *pvParameters);
void Task_Read_Inputs(void *argument);
void Task_Update_Display(void *argument);
void init_uids(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
	/* USER CODE BEGIN 1 */

	/* USER CODE END 1 */

	/* MCU Configuration--------------------------------------------------------*/

	/* Reset of all peripherals, Initializes the Flash interface and the Systick. */
	HAL_Init();

	/* USER CODE BEGIN Init */

	/* USER CODE END Init */

	/* Configure the system clock */
	SystemClock_Config();

	/* USER CODE BEGIN SysInit */

	/* USER CODE END SysInit */

	/* Initialize all configured peripherals */
	MX_GPIO_Init();
	MX_SPI1_Init();
	MX_ADC1_Init();
	/* USER CODE BEGIN 2 */
	LcdInit();

	//EEPROM
	init_uids();

	//7 segment
	starting_show();

	//RC522
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);  // CS High (inactive)
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);  // RST High (not reset)
	RC522_Init();

	LcdFxn(0, 0x01);
	//lprint(0x80, "Welcome");
	//HAL_Delay(1500);
	LcdFxn(0, 0x01);
	xTaskCreate(vRFIDtask, "rfid", 256, NULL, 1, &tk1); // Priority 1

	vTaskStartScheduler();
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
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
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
	RCC_OscInitStruct.PLL.PLLM = 16;
	RCC_OscInitStruct.PLL.PLLN = 192;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
		Error_Handler();
	}
}

/* USER CODE BEGIN 4 */

//=====================================HELPERS=================================================
bool is_button_pressed(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin) {
	if (HAL_GPIO_ReadPin(GPIOx, GPIO_Pin) == GPIO_PIN_RESET) {
		vTaskDelay(pdMS_TO_TICKS(20)); // debounce
		if (HAL_GPIO_ReadPin(GPIOx, GPIO_Pin) == GPIO_PIN_RESET)
			return true;
	}
	return false;
}

//fuel
void All_LEDs_Off(void) {
	HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BLUE_LED_PORT, BLUE_LED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(WHITE_LED_PORT, WHITE_LED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(YELLOW_LED_PORT, YELLOW_LED_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GREEN_LED_PORT, GREEN_LED_PIN, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, GPIO_PIN_RESET);
}

//=========================TASKS===============================================================
void vRFIDtask(void *pvParameters) {
	uint8_t uid[5];
	char buffer[32];
	char stored_uid[PASSWORD_LENGTH + 1];
	BaseType_t access_granted = pdFALSE;

	for (;;) {
		if (RC522_Check(uid) == MI_OK) {
			sprintf(buffer, "%02X%02X%02X%02X", uid[0], uid[1], uid[2], uid[3]);
			printf("UID: %s\r\n", buffer);

			access_granted = pdFALSE;

			// 🔹 Compare scanned UID with EEPROM-stored UIDs
			for (uint8_t user = 0; user < USER_COUNT; user++) {
				eeprom_read_password(user, stored_uid);
				if (strcmp(buffer, stored_uid) == 0) {
					access_granted = pdTRUE;
					break;
				}
			}

			if (access_granted) {
				LcdFxn(0, 0x01);
				lprint(0x80, "Access Granted!");
				lprint(0xC0, buffer);
				//HAL_Delay(1500);
				vTaskDelay(pdMS_TO_TICKS(1500));

				LcdFxn(0, 0x01);
				lprint(0x80, "A)Entry B)Logout");
				lprint(0xC0, "C) Scan new card");

				while (1) {
					if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET) // A) Entry
							{
						LcdFxn(0, 0x01);
						lprint(0x80, "Welcome");
						xTaskCreate(Task_Read_Inputs, "ReadInputs", 512, NULL,2, NULL); // High priority
						xTaskCreate(Task_Update_Display, "UpdateDisplay", 1024,NULL, 1, NULL); // Low priority
						HAL_Delay(1500);
						LcdFxn(0, 0x01);
						vTaskSuspend(NULL);
					} else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3)
							== GPIO_PIN_RESET) // B) Logout
							{
						LcdFxn(0, 0x01);
						lprint(0x80, "Logging out...");
						//HAL_Delay(1500);
						vTaskDelay(pdMS_TO_TICKS(1500));
						LcdFxn(0, 0x01);
						break;
					} else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4)
							== GPIO_PIN_RESET) // C) Scan new card
							{
						LcdFxn(0, 0x01);
						lprint(0x80, "Place new card...");

						// Wait for new card
						while (RC522_Check(uid) != MI_OK) {
							vTaskDelay(pdMS_TO_TICKS(200));
						}

						// Get new UID
						sprintf(buffer, "%02X%02X%02X%02X", uid[0], uid[1],
								uid[2], uid[3]);
						LcdFxn(0, 0x01);
						lprint(0x80, "New UID Saved");
						lprint(0xC0, buffer);
						printf("New UID: %s\r\n", buffer);

						// Store new UID to EEPROM (example: overwrite slot 0)
						eeprom_write_password(user++, buffer);
						//HAL_Delay(1500);
						vTaskDelay(pdMS_TO_TICKS(1500));

						LcdFxn(0, 0x01);
						lprint(0x80, "Scan your card...");
						break; // go back to main scan loop
					}

					vTaskDelay(pdMS_TO_TICKS(100));
				}
			} else {
				LcdFxn(0, 0x01);
				lprint(0x80, "Access Denied!");
				lprint(0xC0, buffer);
				//HAL_Delay(1500);
				vTaskDelay(pdMS_TO_TICKS(1500));
				LcdFxn(0, 0x01);
			}
		} else {
			lprint(0x80, "Scan your card...");
		}

		vTaskDelay(pdMS_TO_TICKS(300));
	}
}

//void Task_Read_Inputs(void *argument) {
//	flag = 1; // Confirm task is running
//
//	while (1) {
//		// --- 1. Manually Start the ADC ---
//		HAL_ADC_Start(&hadc1);
//
//		// --- 2. Wait for conversion to finish (Polling) ---
//		// We wait up to 10ms, but it usually takes microseconds
//		if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
//			// --- 3. Read the value ---
//			g_adc_raw = HAL_ADC_GetValue(&hadc1);
//		}
//		// --- 4. Calculate Percentage ---
//		g_fuel_percent = (g_adc_raw * 100) / 4095;
//		//TM1637_display_digit(0,(g_fuel_percent/100)%10,(g_fuel_percent/10)%10, g_fuel_percent%10);
//		int d2 = (g_fuel_percent / 100) % 10;   // Hundreds
//		int d1 = (g_fuel_percent / 10) % 10;   // Tens
//		int d0 = g_fuel_percent % 10;           // Ones
//
//		TM1637_display_digit(8, 9, 0, d2);  // Position 0
//		TM1637_display_digit(8, 9, 1, d1);  // Position 1
//		TM1637_display_digit(8, 9, 2, d0);  // Position 2
//
//		// --- 5. Read Switch (Same as before) ---
//		if (HAL_GPIO_ReadPin(SWITCH_PORT, SWITCH_PIN) == GPIO_PIN_RESET) {
//			g_is_filling = !g_is_filling;
//		}
////        else
////        {
////            g_is_filling = false;
////        }
////		if (g_is_filling){
////			LcdFxn(0, 0x01);
////			lprint(0xC0, "Status:filling");
////		}else{
////			LcdFxn(0, 0x01);
////			lprint(0xC0,"Status:normal");
////		}
////		char buffer[32];
////
////		// Convert bool to 0/1 as string
////		sprintf(buffer, "%d", g_is_filling);
////
////		// Print properly
////		printf("status: %s\n", buffer);
////
////		// Display on LCD
////		lprint(0xC0, buffer);
//
//
//
//		// Run this task 50 times per second
//		vTaskDelay(pdMS_TO_TICKS(20));
//	}
//}
//
//void Task_Update_Display(void *argument) {
//	status = 1;
//	static uint32_t blink_counter = 0; // Counter to create blink patterns
//
//	while (1) {
//		blink_counter++;
//
//		// Create blink "clocks"
//		// Fast blink: 100ms on, 100ms off (200ms period)
//		bool fast_blink_on = (blink_counter % 2 == 0);
//		// Slow blink: 500ms on, 500ms off (1000ms period)
//		bool slow_blink_on = (blink_counter % 10 == 0);
//
//		// Get a local copy of the global variables for stable logic
//		uint8_t level = g_fuel_percent;
//		bool filling = g_is_filling;
//
//		// --- Reset all LEDs at the start of the loop ---
//		All_LEDs_Off();
//
//		// --- 1. Status LED Logic (Works in both modes) ---
//		//lprint(0xC0, " Status: normal");
//		if (level < 2) {
//			if (fast_blink_on)
//				HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Tank Empty");
//		} else if (level < 20) {
//			if (slow_blink_on)
//				HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Fuel Low");
//		} else if (level < 40) {
//			HAL_GPIO_WritePin(BLUE_LED_PORT, BLUE_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Fuel Moderate");
//		} else if (level < 60) {
//			HAL_GPIO_WritePin(WHITE_LED_PORT, WHITE_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Fuel ok");
//		} else if (level < 80) {
//			HAL_GPIO_WritePin(YELLOW_LED_PORT, YELLOW_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Fuel Good”");
//		} else {
//			HAL_GPIO_WritePin(GREEN_LED_PORT, GREEN_LED_PIN, GPIO_PIN_SET);
//			lprint(0x80, "Fuel Great”");
//		}
//
//		// --- 2. Bargraph Logic ---
//
//		// First, determine which LEDs should be on (solid)
//		if (level >= 1)
//			HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, GPIO_PIN_SET);
//		if (level >= 10)
//			HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, GPIO_PIN_SET);
//		if (level >= 20)
//			HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, GPIO_PIN_SET);
//		if (level >= 40)
//			HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, GPIO_PIN_SET);
//		if (level >= 60)
//			HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, GPIO_PIN_SET);
//		if (level >= 80)
//			HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, GPIO_PIN_SET);
//		if (level >= 98)
//			HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, GPIO_PIN_SET);
//		// Note: 100% (full) is handled by the >= 98 case.
//
//		// Now, apply the "Filling" blinking override if necessary
//		if (filling) {
//			//lprint(0xC0, " Status: filling");
//			if (level < 10) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, GPIO_PIN_RESET);
//			} else if (level < 20) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, GPIO_PIN_RESET);
//			} else if (level < 40) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, GPIO_PIN_RESET);
//			} else if (level < 60) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, GPIO_PIN_RESET);
//			} else if (level < 80) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, GPIO_PIN_RESET);
//			} else if (level < 98) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, GPIO_PIN_RESET);
//			} else if (level < 100) {
//				if (slow_blink_on)
//					HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, GPIO_PIN_SET);
//				else
//					HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, GPIO_PIN_RESET);
//			}
//			// If level is 100, all LEDs are solid on, no blinking.
//		}
//
//		// Run this display task 10 times per second (100ms delay)
//		vTaskDelay(pdMS_TO_TICKS(100));
//	}
//}

void Task_Read_Inputs(void *argument) {
    flag = 1; // Confirm task is running

    static uint8_t lastSwitch = 1;   // For debounce

    while (1) {

        // --- 1. Start ADC ---
        HAL_ADC_Start(&hadc1);

        // --- 2. Wait for conversion ---
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
            g_adc_raw = HAL_ADC_GetValue(&hadc1);
        }

        // --- 3. Convert to percentage ---
        g_fuel_percent = (g_adc_raw * 100) / 4095;

        // --- 4. TM1637 Display Update ---
        int d2 = (g_fuel_percent / 100) % 10;   // Hundreds
        int d1 = (g_fuel_percent / 10) % 10;    // Tens
        int d0 = g_fuel_percent % 10;           // Ones

        TM1637_display_digit(8, 9, 0, d2);
        TM1637_display_digit(8, 9, 1, d1);
        TM1637_display_digit(8, 9, 2, d0);

        // --- 5. Switch Reading (Debounced Toggle) ---
        uint8_t current = HAL_GPIO_ReadPin(SWITCH_PORT, SWITCH_PIN);

        if (current == GPIO_PIN_RESET && lastSwitch == GPIO_PIN_SET) {
            g_is_filling = !g_is_filling;   // Toggle ONCE per press
        }

        lastSwitch = current;

        // No LCD printing here anymore!
        // (Handled in Task_Update_Display)

        vTaskDelay(pdMS_TO_TICKS(20));   // 50 Hz
    }
}

void Task_Update_Display(void *argument) {
    status = 1;
    static uint32_t blink_counter = 0;

    while (1) {
        blink_counter++;

        bool fast_blink_on = (blink_counter % 2 == 0);   // 100ms
        bool slow_blink_on = (blink_counter % 10 == 0);  // 500ms

        uint8_t level = g_fuel_percent;
        bool filling = g_is_filling;

        // Clear all LEDs first
        All_LEDs_Off();

        // Clear LCD before printing new top row message
        LcdFxn(0, 0x01);

        // ---------------------------------------------------
        //                 STATUS LED + LCD TEXT
        // ---------------------------------------------------
        if (level < 2) {
            if (fast_blink_on)
                HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Tank Empty");
        }
        else if (level < 20) {
            if (slow_blink_on)
                HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Fuel Low");
        }
        else if (level < 40) {
            HAL_GPIO_WritePin(BLUE_LED_PORT, BLUE_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Fuel Moderate");
        }
        else if (level < 60) {
            HAL_GPIO_WritePin(WHITE_LED_PORT, WHITE_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Fuel OK");
        }
        else if (level < 80) {
            HAL_GPIO_WritePin(YELLOW_LED_PORT, YELLOW_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Fuel Good");
        }
        else {
            HAL_GPIO_WritePin(GREEN_LED_PORT, GREEN_LED_PIN, GPIO_PIN_SET);
            lprint(0x80, "Fuel Great");
        }

        // Bottom row shows Filling / Normal
        if (filling)
            lprint(0xC0, "Status: Filling");
        else
            lprint(0xC0, "Status: Normal");

        // ---------------------------------------------------
        //                    BAR GRAPH LEDs
        // ---------------------------------------------------

        if (level >= 1)  HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, GPIO_PIN_SET);
        if (level >= 10) HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, GPIO_PIN_SET);
        if (level >= 20) HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, GPIO_PIN_SET);
        if (level >= 40) HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, GPIO_PIN_SET);
        if (level >= 60) HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, GPIO_PIN_SET);
        if (level >= 80) HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, GPIO_PIN_SET);
        if (level >= 98) HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, GPIO_PIN_SET);

        // If filling → blink only the current bar
        if (filling) {
            if (level < 10) {
                HAL_GPIO_WritePin(BAR1_PORT, BAR1_PIN, slow_blink_on);
            }
            else if (level < 20) {
                HAL_GPIO_WritePin(BAR2_PORT, BAR2_PIN, slow_blink_on);
            }
            else if (level < 40) {
                HAL_GPIO_WritePin(BAR3_PORT, BAR3_PIN, slow_blink_on);
            }
            else if (level < 60) {
                HAL_GPIO_WritePin(BAR4_PORT, BAR4_PIN, slow_blink_on);
            }
            else if (level < 80) {
                HAL_GPIO_WritePin(BAR5_PORT, BAR5_PIN, slow_blink_on);
            }
            else if (level < 98) {
                HAL_GPIO_WritePin(BAR6_PORT, BAR6_PIN, slow_blink_on);
            }
            else if (level < 100) {
                HAL_GPIO_WritePin(BAR7_PORT, BAR7_PIN, slow_blink_on);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100)); // 10 Hz update
    }
}


/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM2 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM2) {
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
