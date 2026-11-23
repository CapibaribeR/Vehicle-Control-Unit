/*
 * MotorNOVA15.c
 *
 *  Created on: May 14, 2025
 *      Author: Lucas
 */

#include "MotorNOVA15.h"
#include <math.h>

// CAN setup



void CAN_Setup(FDCAN_TxHeaderTypeDef *TxHeader){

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
		//HAL_Delay(1);
	}

}




void LogCANMotor(uint8_t *RxData, uint16_t *Motor_Data){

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


}


void LogCANBMS(uint8_t *RxData, uint16_t *BMS_Data){

	 BMS_Data[0]          =    (RxData[0] / 2);

     float raw_low_cell_voltage =    (RxData[3]<< 8) | RxData[4];
     BMS_Data[1]        =    raw_low_cell_voltage / 10000.0f;

     float raw_avg_cell_voltage =    (RxData[5]<< 8) | RxData[6];
     BMS_Data[2]           =    raw_avg_cell_voltage / 10000.0f;

}



void LogCANBMS2(uint8_t *RxData, uint16_t *BMS_Data2){

	BMS_Data2[0] = RxData[0];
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


void General_CAN_send (uint32_t *ms_counter, FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader, float DIFF_GAIN, float apps_percentage, float bse_percentage, float speed, int SD_key, int Mode_key, bool RTD){





    uint8_t General_TxData[8] = {};


    General_TxData[0] = 0;
    General_TxData[1] = (int) (DIFF_GAIN * 100);
    General_TxData[2] = (int) apps_percentage;
    General_TxData[3] = (int) bse_percentage;
    General_TxData[4] = (int) speed;
    General_TxData[5] = (int) SD_key;
    General_TxData[6] = (int) Mode_key;
    General_TxData[7] = (int) RTD;

	TxHeader->Identifier = 0x334;


		         if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, TxHeader, General_TxData) == HAL_OK){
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
	 float vL;
	 float vR;
	 float wheel_rpm1;
	 float wheel_rpm2;
     wheel_rpm1 = motor_rpm1 / GEAR_RATIO;
     vL = wheel_rpm1 * (float)M_PI * WHEEL_DIAMETER * 0.06f;
     wheel_rpm2 = motor_rpm2 / GEAR_RATIO;
     vR = wheel_rpm2 * (float)M_PI * WHEEL_DIAMETER * 0.06f;

    return 0.5f * (vL + vR);
}

 int max(int a, int b) {
	 return (a > b) ? a : b;
 }

void Temp_maintain(uint32_t *ms_counter, uint32_t *last_temp_check,  uint8_t Temp_inv1, uint8_t Temp_inv2, uint8_t Temp_motor1, uint8_t Temp_motor2, int speed,uint8_t *temp_max_sys)
{

	if ((ms_counter - last_temp_check) >= 3000)  {		 //RUN EVERY 3 seconds and check temp control


    uint8_t Temp_sys_1 = max(Temp_inv1, Temp_motor1);
    uint8_t Temp_sys_2 = max(Temp_inv2, Temp_motor2);

     *temp_max_sys = max(Temp_sys_1, Temp_sys_2);




    /* ---------------- Sys 1 ---------------- */

	static uint8_t pump1_state = 0;

	    if ((Temp_sys_1 >= PUMP_ON_TEMP) || (speed > 0)){
	    	pump1_state = 1;
	    }

	    if (speed == 0) {

	     if (Temp_sys_1 <= PUMP_OFF_TEMP)
	     {

	    	pump1_state = 0;
	     }

	     else {
	    	 pump1_state = 1;
	     }

	    }

	    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, pump1_state ? GPIO_PIN_RESET : GPIO_PIN_SET);



	 static uint8_t pump2_state = 0;

		  if ((Temp_sys_2 >= PUMP_ON_TEMP) || (speed > 0)){
		    	pump2_state = 1;
		  }

		  if (speed == 0) {

		   if (Temp_sys_2 <= PUMP_OFF_TEMP)
		   {

		     pump2_state = 0;
		   }

		   else {
		     pump2_state = 1;
		   }

		  }

		 HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, pump2_state ? GPIO_PIN_RESET : GPIO_PIN_SET);




    // Controle da ventoinha com histerese
    static uint8_t fan1_state = 0;

    if (Temp_sys_1 >= FAN_ON_TEMP)
        fan1_state = 1;
    else if (Temp_sys_1 <= FAN_OFF_TEMP)
        fan1_state = 0;

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, fan1_state ? GPIO_PIN_RESET : GPIO_PIN_SET);

    /* ---------------- Sys 2 ---------------- */

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, GPIO_PIN_SET);

    static uint8_t fan2_state = 0;

    if (Temp_sys_2 >= FAN_ON_TEMP)
        fan2_state = 1;
    else if (Temp_sys_2 <= FAN_OFF_TEMP)
        fan2_state = 0;

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, fan2_state ? GPIO_PIN_RESET : GPIO_PIN_SET);

	  last_temp_check = ms_counter;

}
}

float interpolate(float x, float x0, float y0, float x1, float y1) {
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}





float calmdown_krl(bool endurance_mode, float temp_motor_inverter, float temp_battery,
        float current_soc_percent, float min_cell_voltage){


    // --- 1. DERATING TÉRMICO DO MOTOR / INVERSOR (Limite crítico: 55°C) ---
    float thermal_limit_motor = 1.0f;

    if (temp_motor_inverter > 45.0f) {
        // Inicia o corte preventivo aos 45°C e chega a 60% de potência ao atingir o limite crítico de 55°C
        if (temp_motor_inverter <= 55.0f) {
            thermal_limit_motor = interpolate(temp_motor_inverter, 45.0f, 1.0f, 55.0f, 0.60f);
        } else {
            thermal_limit_motor = 0.60f; // Teto de segurança se passar dos 55°C
        }
    }

    // --- 2. DERATING TÉRMICO DA BATERIA (Limite crítico: 50°C) ---
    float thermal_limit_battery = 1.0f;

    if (temp_battery > 40.0f) {
        // Inicia o corte preventivo aos 40°C e chega a 60% de potência ao atingir o limite crítico de 50°C
        if (temp_battery <= 50.0f) {
            thermal_limit_battery = interpolate(temp_battery, 40.0f, 1.0f, 50.0f, 0.60f);
        } else {
            thermal_limit_battery = 0.60f; // Teto de segurança se passar dos 55°C
        }
    }

    // Pega o limite térmico mais restritivo entre o motor/inversor e a bateria
    float thermal_limit = (thermal_limit_motor < thermal_limit_battery) ? thermal_limit_motor : thermal_limit_battery;

    // --- 3. LIMITAÇÃO DE BATERIA (Específica para o Enduro: SoC e Tensão) ---
    float battery_energy_limit = 1.0f;
    float soc_limit = 1.0f;


    if (endurance_mode) {
        // A. Limite baseado no SoC
        if (current_soc_percent > 60.0f) {
            soc_limit = 1.0f;
        } else if (current_soc_percent > 40.0f) {
            soc_limit = interpolate(current_soc_percent, 40.0f, 0.85f, 60.0f, 1.0f);
        } else if (current_soc_percent > 25.0f) {
            soc_limit = interpolate(current_soc_percent, 25.0f, 0.70f, 40.0f, 0.85f);
        } else {
            soc_limit = 0.60f; // Bateria criticamente baixa
        }

    }

    else{
        // A. Limite baseado no SoC
        if (current_soc_percent > 30.0f) {
            soc_limit = 1.0f;
        } else if (current_soc_percent > 15.0f) {
            soc_limit = interpolate(current_soc_percent, 25.0f, 0.85f, 40.0f, 1.0f);
        } else if (current_soc_percent > 10.0f) {
            soc_limit = interpolate(current_soc_percent, 15.0f, 0.70f, 25.0f, 0.85f);
        } else {
            soc_limit = 0.60f; // Bateria criticamente baixa
        }
    }


        // B. Limite baseado no Sag de Tensão por Célula
        float voltage_limit = 1.0f;
        float voltage_threshold_low = 3.4f;
        float voltage_threshold_crit = 3.2f;

        if (min_cell_voltage < voltage_threshold_low) {
            if (min_cell_voltage > voltage_threshold_crit) {
                voltage_limit = interpolate(min_cell_voltage, voltage_threshold_crit, 0.5f, voltage_threshold_low, 1.0f);
            } else {
                voltage_limit = 0.5f;
            }
        }

        battery_energy_limit = (soc_limit < voltage_limit) ? soc_limit : voltage_limit;


    // Retorna o fator multiplicador final mais restritivo (entre térmico e energia)
    return thermal_limit * battery_energy_limit;
}




