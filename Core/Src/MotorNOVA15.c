/*
 * MotorNOVA15.c
 *
 *  Created on: May 14, 2025
 *      Author: Lucas
 */

#include "MotorNOVA15.h"
#include <math.h>

// CAN setup



void CAN_Motor_Setup(FDCAN_TxHeaderTypeDef *TxHeader){

	TxHeader->IdType = FDCAN_STANDARD_ID;					//
	TxHeader->TxFrameType = FDCAN_DATA_FRAME;				//
	TxHeader->DataLength = FDCAN_DLC_BYTES_8;				//
	TxHeader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;		//
	TxHeader->BitRateSwitch = FDCAN_BRS_OFF;				//
	TxHeader->FDFormat = FDCAN_CLASSIC_CAN;				// CAN 2.0 [Classic CAN]
	TxHeader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;		//
	TxHeader->MessageMarker = 0;							//
}

void CAN_General_Setup(FDCAN_TxHeaderTypeDef *TxHeader){

	TxHeader->IdType = FDCAN_STANDARD_ID;					//
	TxHeader->TxFrameType = FDCAN_DATA_FRAME;				//
	TxHeader->DataLength = FDCAN_DLC_BYTES_8;				//
	TxHeader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;		//
	TxHeader->BitRateSwitch = FDCAN_BRS_OFF;				//
	TxHeader->FDFormat = FDCAN_CLASSIC_CAN;				// CAN 2.0 [Classic CAN]
	TxHeader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;		//
	TxHeader->MessageMarker = 0;							//
}

void CAN_DIff_Setup(FDCAN_TxHeaderTypeDef *TxHeader){

	TxHeader->Identifier = 0x334;
	TxHeader->IdType = FDCAN_STANDARD_ID;					//
	TxHeader->TxFrameType = FDCAN_DATA_FRAME;				//
	TxHeader->DataLength = FDCAN_DLC_BYTES_8;				//
	TxHeader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;		//
	TxHeader->BitRateSwitch = FDCAN_BRS_OFF;				//
	TxHeader->FDFormat = FDCAN_CLASSIC_CAN;				// CAN 2.0 [Classic CAN]
	TxHeader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;		//
	TxHeader->MessageMarker = 0;							//
}


// Send Duty Cycle to the motor
void Send_to_Controller(FDCAN_HandleTypeDef *hfdcan,
	FDCAN_TxHeaderTypeDef *TxHeader,uint16_t PWM,uint8_t MotorNum){

	// Choose between motor 1 and 2
	if(MotorNum == 1){
		TxHeader->Identifier = CONTROLLER_TX_ID;
	}
	else{
		TxHeader->Identifier = CONTROLLER_TX_ID_2;
	}

	uint16_t Dc_PWM;
	Dc_PWM = 100*(uint16_t)(PWM/100);


	// MSG Setup
	uint8_t Controller_TxData[8]={};        // Creates Empty Can message

	Controller_TxData[0] = MAX_RPM_LIMIT & 0xFF;                        // LSB max RPM
	Controller_TxData[1] = MAX_RPM_LIMIT >> 8;                          // MSB max RPM
	Controller_TxData[2] = MOTOR_POLE_PAIRS;                     // Constant (15 pairs)
	Controller_TxData[3] = Dc_PWM & 0xFF;                        // LSB PWM (DutyCycle)
	Controller_TxData[4] = Dc_PWM >> 8;                          // MSB PWM (DutyCycle)
	Controller_TxData[5] = MAX_CURRENT_LIMIT & 0xFF;             // Current's  LSB;
	Controller_TxData[6] = MAX_CURRENT_LIMIT >> 8;               // Current's  MSB;
	Controller_TxData[7] = 0b00000000;                           // b7: 0 = Throtle || 1 = Brake 0

	// Send Message and checks for errors
	if( HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, TxHeader, Controller_TxData) != HAL_OK){
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1,1); // Yellow LED

//		// If you tried to send msgs without a tranceiver or Motor enabled
	    if (__HAL_FDCAN_GET_FLAG(hfdcan, FDCAN_FLAG_BUS_OFF))
	    {
	        HAL_FDCAN_DeInit(hfdcan);		// Disable CAN
	        HAL_Delay(5);					// Waits 5 ms
	        HAL_FDCAN_Init(hfdcan);		// Enable CAN
	        HAL_FDCAN_Start(hfdcan);		// Start CAN
	        HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); // Enable IT
	    }

	}
	else{


		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, 0); // Yellow LED
		HAL_Delay(1);
	}

}




void LogCANMotor(uint8_t *RxData, uint16_t *Motor_Data, uint16_t *Raw_MotorData){

    //Aux variables
    uint16_t Voltage_Hb  = 0;    // Voltage High byte
    uint16_t Voltage_int = 0;    // Voltage Low Byte

    // Msg Counter
    Motor_Data[0] = RxData[0] & 0xF;

    // Voltage
    Voltage_Hb = RxData[0] >> 4;                  // Band together Hb and Lb
    Voltage_int = (Voltage_Hb<<8) | RxData[1];
    Motor_Data[1] = Voltage_int/10;

    // Temperature
    Motor_Data[2] = RxData[2]-100;         //Range[0-255],Temp Range [-100°C to 155°C]
    Motor_Data[3] = RxData[3]-100;         //Range[0-255],Temp Range [-100°C to 155°C]

    // Velocity (RPM)
    Motor_Data[4]= (RxData[5]<< 8) | RxData[4] ;

    // Duty Cycle and Current
    Motor_Data[5]=(RxData[6]/255.0)*1000;
    Motor_Data[6] = RxData[7];



            Raw_MotorData [0]= RxData[0];
            Raw_MotorData [1]= RxData[1];
            Raw_MotorData [2]= RxData[2];
            Raw_MotorData [3]= RxData[3];
            Raw_MotorData [4]= RxData[4];
            Raw_MotorData [5]= RxData[5];
            Raw_MotorData [6]= RxData[6];
            Raw_MotorData [7]= RxData[7];





}

void General_CAN_send (FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader,uint16_t *Raw_MotorData, uint8_t MotorNum){


	if(MotorNum == 1){
		TxHeader->Identifier = 0x331;
	}
	else{
		TxHeader->Identifier = 0x332;
	}

    uint8_t General_TxData[8] = {};


    		General_TxData[0] = Raw_MotorData [0];     // Voltage HIGH byte
    		General_TxData[1] = Raw_MotorData [1];     // Voltage LOW byte
    		General_TxData[2] = Raw_MotorData [2];     // Temperature Controller
    		General_TxData[3] = Raw_MotorData [3];     // Temperature Motor
    		General_TxData[4] = Raw_MotorData [4];     // RPM LOW byte Motor
    		General_TxData[5] = Raw_MotorData [5];     // RPM HIGH byte Motor
		    General_TxData[6] = Raw_MotorData [6];     // PWM (duty cycle)
		    General_TxData[7] = Raw_MotorData [7];     // Current Motor


		         if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, TxHeader, General_TxData) == HAL_OK){
		        	 HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_1); // Yellow LED
		        	 HAL_Delay(1);


		         }


		         else{
		        	 	 	 	HAL_FDCAN_DeInit(hfdcan);		// Disable CAN
		        		        HAL_Delay(5);					// Waits 5 ms
		        		        HAL_FDCAN_Init(hfdcan);		    // Enable CAN
		        		        HAL_FDCAN_Start(hfdcan);		// Start CAN
		         }




}



/// Calculates the left and right RPMs based on the steering angle.
/// RPM_ref Vector with 2 positions [0] = left, [1] = right
/// Ack_rad Steering angle in radians.
/// apps Accelerator pedal value in percentage (0% – 100%), later converted to (0 – 65535)
void Differential_RPM(uint16_t *PWM_ref, float steering_percentage, float apps_percentage, float DIFF_MAX) {

    float deviation = (float)((steering_percentage - 50) / (50));  // [-1, +1] (left or right)
    float angle_rad = deviation * MAX_ACK_ANGLE_RAD;


    // Applies a dead zone and clamps to avoid blow-ups in the tangent calculation
    if (fabsf(angle_rad) < DEADZONE_RAD) angle_rad = 0.0f;
    if (angle_rad > 1.0f)  angle_rad =  1.0f;
    if (angle_rad < -1.0f) angle_rad = -1.0f;


   float Wm_PWM[2];
   float Wv_pwm = (float)((uint16_t)((apps_percentage/100.0f) * 65535.0f));      // Converts the percentage to 16-bit units (accepted by the motor)


   // Differential factor computed from the steering angle (the gain can be adjusted — higher = more aggressive differential)
    float delta_w = Wv_pwm * DIFF_CONST * tanf(angle_rad);

    // Limits the left/right difference
    float max_diff = Wv_pwm *  DIFF_MAX;  // set max diff between wheels (regulated by speed and/or pilot)
    if (delta_w >  max_diff) delta_w =  max_diff;
    if (delta_w < -max_diff) delta_w = -max_diff;


    // Computes left and right RPMs
    Wm_PWM[0] = Wv_pwm + delta_w;  // left
    Wm_PWM[1] = Wv_pwm - delta_w;  // right

    // Saturation and cast to uint16_t
    for (int i = 0; i < 2; i++)
    {
        if (Wm_PWM[i] > 65535.0f) Wm_PWM[i] = 65535.0f;
        if (Wm_PWM[i] < 0.0f)     Wm_PWM[i] = 0.0f;

        PWM_ref[i] = (uint16_t)(Wm_PWM[i]);
    }
}


void Diff_CAN_send (FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader, uint8_t DIFF_LEVEL, float DIFF_GAIN, float apps_percentage, float steering_percentage, float speed){


    uint8_t DIFF_TxData[8] = {};


    DIFF_TxData[0] = DIFF_LEVEL;
    DIFF_TxData[1] = (int)(DIFF_GAIN * 100);
    DIFF_TxData[2] = (int)apps_percentage;
    DIFF_TxData[3] = (int)steering_percentage;
    DIFF_TxData[4] = (int)speed;
    DIFF_TxData[5] = 0;
    DIFF_TxData[6] = 0;
    DIFF_TxData[7] = 0;


		         if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, TxHeader, DIFF_TxData) == HAL_OK){
		        	 HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_1); // Yellow LED
		         }


		         else{
		        	 	 	 	HAL_FDCAN_DeInit(hfdcan);		// Disable CAN
		        		        HAL_Delay(5);					// Waits 5 ms
		        		        HAL_FDCAN_Init(hfdcan);		    // Enable CAN
		        		        HAL_FDCAN_Start(hfdcan);		// Start CAN
		         }


}



// Function to extract car speed from Motors RPMs
 float speed_kmh(uint16_t motor_rpm1, uint16_t motor_rpm2) {
    float wheel_rpm1 = motor_rpm1 / GEAR_RATIO;
    float vL = wheel_rpm1 * (float)M_PI * WHEEL_DIAMETER * 0.06f;
    float wheel_rpm2 = motor_rpm2 / GEAR_RATIO;
    float vR = wheel_rpm2 * (float)M_PI * WHEEL_DIAMETER * 0.06f;

    return 0.5f * (vL + vR);
}





