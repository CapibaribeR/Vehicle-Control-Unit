/* USER CODE BEGIN Header */
/**
 * Powertrain Test Code: CAN + ADC
 * ADC: Reads Apps and maps from 0 to 1
 * CAN:
 * 1. Sends msg every 100ms
 * 2. Interrupt with CAN receive, prints msg
 * 3. Sends msg every time it receives
 */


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
#include "cmsis_os.h"
#include "adc.h"
#include "fdcan.h"
#include "memorymap.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "AnalogSensor.h"
#include "MotorNova15.h"
#include "stm32h7xx.h"
#include "core_cm7.h"
// ControlSystem
// Differential

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/*===================== SET SENSORS RANGE ======================*/

#define APPS1_MAX    3275
#define APPS1_MIN    1930
#define APPS2_MAX    475
#define APPS2_MIN    2120
#define BSE_MAX      3450
#define BSE_MIN      1200
#define STEERING_MIN 1350
#define STEERING_MAX 3100

/*===================== CAN VARIABLES ======================*/

FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;

uint8_t RxData[8];


HAL_StatusTypeDef txStatus; // define this somewhere globally or static

/*===================== MOTOR DATA ======================*/

uint16_t Motor1_Data[8]={};		// Save Logged Motor 1 Data
uint16_t Motor2_Data[8]={};		// Save Logged Motor 2 Data

uint16_t BMSData[8]={};		// Save Logged Motor 1 Data
uint16_t BMSData2[8]={};		// Save Logged Motor 2 Data



/*===================== SENSORS VARIABLES ======================*/

//APPS1 variables
uint16_t apps1 = 0;
uint32_t out_of_range_time_1 = 0;
uint8_t is_out_of_range_1 = 0;
float apps1_percentage = 0;

//APPS2 variables
uint16_t apps2 = 0;
uint32_t out_of_range_time_2 = 0;
uint8_t is_out_of_range_2 = 0;
float apps2_percentage = 0;

//BSE variables
uint16_t bse = 0;
uint32_t out_of_range_time_3 = 0;
uint8_t is_out_of_range_3 = 0;
float bse_percentage = 0;

//Steering Wheel variables
uint16_t steering = 0;
uint32_t out_of_range_time_4 = 0;
uint8_t is_out_of_range_4 = 0;
float steering_percentage = 0;

// APPS implausibility
uint8_t is_apps_implausible = 0;
uint32_t apps_implausibility_time = 0;

// Bppc implausibility
uint8_t is_bppc_implausible = 0;

//Bools Implausibility
bool apps1_out_of_range     = false;
bool apps2_out_of_range     = false;
bool bse_out_of_range       = false;
bool steering_out_of_range  = false;
bool PlausibilityBrakePedal = false;
bool ImplausibilityAPPS     = false;
bool RTD                    = false;



//Keys

int SD_key   = 0;  //0 = loggind SD / 1 = Not loggind SD
int Mode_key = 0;  //0 = normal mode / 1 = edurance mode


/*===================== DIFF VARIABLES ======================*/

//PWM with DIFF
uint16_t PWM_output[2];    // [0] = left, [1] = right

//DIFF variables
int speed               = 0;
float DIFF_MAX          = 0;


/*===================== FLAGS (and aux) ======================*/

int flag_start_can    = 0;
int flag_interrupt    = 0;
int flag_send_msg     = 0;
int flag_filter	      = 0;
uint8_t ISR_CAN_FLAG  = 0; 		// 1: Msg Received, 0: Msg Sent

volatile uint8_t motors_received        = 0;
volatile uint8_t motor1_received        = 0;
volatile uint8_t motor2_received        = 0;
volatile uint32_t motor_last_rx         = 0;
 uint32_t last_temp_check       = 0;
 uint32_t last_generalCAN_send  = 0;
 uint32_t last_SB_toggle  = 0;


uint8_t temp_max_sys = 0;


uint32_t ms_counter;

int contatorcounter = 600;
/*===================== BOOLS, FUNCTIONS AND HANDLERS ======================*/

bool StartButton_pressed() {

    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8) == GPIO_PIN_RESET){

    	return true;

    	   HAL_Delay(800);

    }
    else{
    	return false;
    }
}


bool Is_contator_closed_RTDS() {

    if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == GPIO_PIN_RESET){

    	return true;
    }

    else{

    	return false;
    }
}



bool Is_contator_closed() {

    if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == GPIO_PIN_RESET){

    	contatorcounter = 200;

    }

    else{

    	contatorcounter--;
    }



	if (contatorcounter > 10){

    	return true;

	}

	else{

    	return false;
	}


}


void ReadytoDrive(){



	if ((bse_percentage >= 10) && (apps1_percentage == 0) && (Is_contator_closed_RTDS())){

		if ((ms_counter -  last_SB_toggle) > 500){
	      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_10); 	// SB Light
	      last_SB_toggle = ms_counter;
		}



		if (StartButton_pressed()){

     	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 0);	// Red LED Off
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 1); 	// Green LED
		 HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10,1);   // SB Light


         RTD = true;

         // Run RTDS (Buzzer)
           HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15,1);
       	   HAL_Delay(200);
           HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15,0);
       	   HAL_Delay(500);


	}
	}
	else{
		 HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 1);	// Red LED On
		 HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10,0);   // SB Light

	     RTD = false;
	}
}




void ShutdownProtocol(){

	if (!(Is_contator_closed()) || ((bse_percentage > 10.0) && StartButton_pressed()))  { // check if HV was turned off / car manually turned off
	__disable_irq();         // turn off interrupitions
	 NVIC_SystemReset();      // calls reset

   }
}



void SET_DIFF_MAX(){


	    if (speed <= 20.0f) {
	        DIFF_MAX = 0.21f; // 21% até 20 km/h
	    } else if (speed <= 40.0f) {
	        DIFF_MAX = interpolate(speed, 20.0f, 0.21f, 40.0f, 0.16f); // 21% -> 16%
	    } else if (speed <= 60.0f) {
	        DIFF_MAX = interpolate(speed, 40.0f, 0.16f, 60.0f, 0.10f); // 16% -> 10%
	    } else if (speed <= 75.0f) {
	        DIFF_MAX = interpolate(speed, 60.0f, 0.10f, 75.0f, 0.04f); // 10% -> 4%
	    } else if (speed <= 80.0f) {
	        DIFF_MAX = interpolate(speed, 75.0f, 0.04f, 80.0f, 0.00f); // 4% -> 0%
	    } else {
	        DIFF_MAX = 0.0f;  // Acima de 80 km/h travado
	    }

}



void Check_painel_keys(){

	if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_14) == GPIO_PIN_RESET){
		Mode_key = 0;
	}

	else {
		Mode_key = 1;
	}

	if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_15) == GPIO_PIN_RESET){
		SD_key = 0;
	}

	else{
		SD_key = 1;
	}
}


void MotorState(){

	if ((ms_counter - motor_last_rx) >= 500){

     	  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,GPIO_PIN_RESET);
	}

	else{

	   	  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,GPIO_PIN_SET);  //turn green led motor
	}
}

//TaskHandle_t ControlTaskHandle;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */
//void ControlTask(void *argument);



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//uint8_t RxBuffer1[8];
//uint8_t RxBuffer1[8];
//int indx =0;



// CAN RX, Callback Function
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
//	 BaseType_t xHigherPriorityTaskWoken;
//	 xHigherPriorityTaskWoken = pdFALSE;

  // Checks if the message was received and Saved
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET){
    HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);	// Reads message

    // Saves Corresponding message [From motor 1 or 2]
    if(RxHeader.Identifier == CONTROLLER_RX_ID){
    	 motor1_received = 1;
      LogCANMotor(RxData, Motor1_Data);
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);	// Toggle Green LED
    }

    if(RxHeader.Identifier == CONTROLLER_RX_ID_2){
   	 motor2_received = 1;
   	  LogCANMotor(RxData, Motor2_Data);
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14); 	// Red LED

    }

    /*if(RxHeader.Identifier == BMS_DATA_1_ID){
   	  LogCANBMS(RxData, BMSData);

    }

    if(RxHeader.Identifier == BMS_DATA_2_ID){
   	  LogCANBMS2(RxData, BMSData2);

    }

*/
    // Turns on the Interrupt again
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);



  if (motor1_received && motor2_received){
  motor1_received = 0;
  motor2_received = 0;
  motors_received = 1;

        motor_last_rx = ms_counter;

    }

  }
  else{
	  // Turns on Red LED to show message Error
	//  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 0);
  }


}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and th'e Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_ADC3_Init();
  MX_FDCAN2_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_TIM2_Init();

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim2);


	HAL_Delay(1000);









  // CAN Setup
  CAN_Setup(&TxHeader);



  if(HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
      flag_start_can =1;
  }


  // Start CAN Rx Interrupt
  if(HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14,1);
      flag_interrupt =1;
  }



// FreeRTOS
 // xTaskCreate(ControlTask, "ControlTask", 1024, NULL, 2, NULL);



  /* USER CODE END 2 */

  /* Call init function for freertos objects (in cmsis_os2.c) */
  //MX_FREERTOS_Init();

  /* Start scheduler */
  //osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

	  if (!RTD) {ReadytoDrive();}
	  if (RTD)  {ShutdownProtocol();}              //Protocol that reset VCU and shutdown the system

	  apps1    = ReadSensors(&hadc1, 15);
	  bse      = ReadSensors(&hadc2, 10);
	  apps2    = ReadSensors(&hadc3, 0);
	  steering = ReadSensors(&hadc3, 6);

		apps1_percentage    = MapSensor2Percentage(apps1, APPS1_MIN, APPS1_MAX);
        apps2_percentage    = MapSensor2Percentage(apps2, APPS2_MIN, APPS2_MAX);
		bse_percentage      = MapSensor2Percentage(bse, BSE_MIN, BSE_MAX);
		steering_percentage = MapSensor2Percentage(steering, STEERING_MIN, STEERING_MAX);

		 //apps1_out_of_range    = CheckOutOfRange(apps1, APPS1_MIN, APPS1_MAX, &is_out_of_range_1, &out_of_range_time_1, &ms_counter);
	     //apps2_out_of_range    = CheckOutOfRange(apps2, APPS2_MIN, APPS2_MAX, &is_out_of_range_2, &out_of_range_time_2, &ms_counter);
	     //bse_out_of_range      = CheckOutOfRange(bse, BSE_MIN, BSE_MAX, &is_out_of_range_3, &out_of_range_time_3, &ms_counter);
	   	 //steering_out_of_range = CheckOutOfRange(steering, STEERING_MIN, STEERING_MAX, &is_out_of_range_4, &out_of_range_time_4, &ms_counter);

		 //PlausibilityBrakePedal = CheckPlausibilityBrakePedal(apps1_percentage, apps2_percentage, bse_percentage, &is_bppc_implausible);
		 //ImplausibilityAPPS     = CheckImplausibilityAPPS(apps1_percentage, apps2_percentage, &is_apps_implausible, &apps_implausibility_time, &ms_counter);


 	  	//Fault_Handler (apps1_out_of_range, apps2_out_of_range, bse_out_of_range, ImplausibilityAPPS, PlausibilityBrakePedal, &apps1_percentage);   //Turn on fault led and Cut engine throttle

		 Brake_light(bse_percentage);

		//if ((ms_counter - last_generalCAN_send) > 500)  {		 //RUN EVERY 0,5 seconds and send aux info to TCU


	     //Check_painel_keys();


		// General_CAN_send (&ms_counter, &hfdcan2, &TxHeader, DIFF_MAX, apps1_percentage, bse_percentage, speed, SD_key, Mode_key, RTD);



        // last_generalCAN_send = ms_counter;


	//	}




	if (RTD){    // when the car is RTD and VCU recieve from 2 motors


	//Temp_maintain (&ms_counter, &last_temp_check, Motor1_Data[2], Motor2_Data[2], Motor1_Data[3], Motor2_Data[3], speed, &temp_max_sys);

   // apps1_percentage = apps1_percentage * calmdown_krl(Mode_key, temp_max_sys, BMSData2[0],BMSData[0],BMSData[1]);

	  //Differential functions
	  //SET_DIFF_MAX(DIFF_MAX, speed);

	  //if (apps1_percentage > 30){apps1_percentage = 30;}
	  Differential_RPM(PWM_output, steering_percentage, apps1_percentage, DIFF_MAX);

	  //Motor commands
	  Send_to_Controller(&hfdcan2, &TxHeader, PWM_output[0], 1);   // Left Motor
	  Send_to_Controller(&hfdcan2, &TxHeader, PWM_output[1], 2);   // Right Motor




//  }

	}

	  HAL_Delay(5);               // main loop delay (needs to be 0 or super low)


  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 9;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
  RCC_OscInitStruct.PLL.PLLFRACN = 3072;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* TIM2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

/* USER CODE BEGIN 4 */

// Only Sends a msg if the Motor sends it first
//void ControlTask(void *argument){
//	uint16_t DcPwm[2];		// Control Signal (PWM's DutyCycle)
//	uint16_t RPM_ref[2];	// Desired Speed in each motor [RPM]
//	uint16_t RPM_c[2];		// Current speed in each motor [RPM]
//	float Steering_Ack;		//

//	 BaseType_t xHigherPriorityTaskWoken;
//	 xHigherPriorityTaskWoken = pdFALSE;
//	portYIELD_FROM_ISR( xHigherPriorityTaskWoken );				// Safe Context Switch

//	while(1)
	//{
      //  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);  // Or some LED

		// Waits for messages from both motors to be received
//	    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);


		// Read Input
		//APPS_16b 	 = ReadApps(&hadc3);		// Read Apps
//		Steering_Ack = ReadSteering(&hadc3); 	// Read Steering

//		RPM_c[0] = Motor1_Data[4];				// Current Speed Motor 1
//		RPM_c[1] = Motor2_Data[4];				// Current Speed Motor 2

		// Apply Differential
		//Motor_Differential_RPM(APPS_16b, Steering, Wm_ref);

		// Update Control Signal [DcPWM]
		// Motor_Control(RPM_ref[0], RPM_c[0], DcPwm[0]);		// Control Motor 1
		// Motor_Control(RPM_ref[1], RPM_c[1], DcPwm[1]); 	// Control Motor 2

		// Open Loop
//		DcPwm[0] = APPS_16b;
//		DcPwm[1] = APPS_16b;


//		Send_to_Controller(&hfdcan1, &TxHeader, DcPwm[0], 1);		// Sends Control Signal to Motor 1
//		osDelay(1);													// Waits 1 ms (for CAN to adjust)
//		Send_to_Controller(&hfdcan1, &TxHeader, DcPwm[1], 2);		// Sends Control Signal to Motor 2
		//osDelay(100);
//	}

//}


/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
	 if (htim->Instance == TIM2)  // Check if the callback is from TIM3
	  {
	    ms_counter++;  // Increment millisecond counter
	  }
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
