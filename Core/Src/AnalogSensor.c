#include "AnalogSensor.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "adc.h"


#define HOLD_TIME_MS 100


uint16_t ReadSensors(ADC_HandleTypeDef *hadc, int chanel){
	uint16_t Adc_input;

if (chanel == 0){       //select apps2 channel
	 ADC_Select_CH0();
}

if (chanel == 6){       //select steering channel
	 ADC_Select_CH6();
}

	// Read ADC value [0 - 12b]
    HAL_ADC_Start(hadc);                     			// Start ADC
    HAL_ADC_PollForConversion(hadc, HAL_MAX_DELAY);     // Wait for conversion (timeout in ms)
	Adc_input = HAL_ADC_GetValue(hadc);   				// Read converted value
    HAL_ADC_Stop(hadc);                     			// Start ADC



	return Adc_input;
}





float MapSensor2Percentage(uint16_t value, uint16_t MIN_INPUT, uint16_t MAX_INPUT){

	float percent;

  percent = ((float)(value - MIN_INPUT)*100.0f) / (float)(MAX_INPUT - MIN_INPUT) ;

	    // Clamp the result to 0%–100%
	    if (percent < 0.0f) percent = 0.0f;
	    if (percent > 100.0f) percent = 100.0f;

	return percent;
}



void Brake_light(float bse_percent){

	  if (bse_percent > 10){

  	  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0,1);
  }
  	  else {
  		  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0,0);
  	  }
}



bool CheckPlausibilityBrakePedal(float apps1_percent, float apps2_percent, float bse_percent, uint8_t *is_bppc_implausible) {

	if((*is_bppc_implausible == 0) && (apps1_percent > 25.0 || apps2_percent > 25.0) && (bse_percent > 10.0)){

		*is_bppc_implausible = 1; // Implausibility confirmed
	}
	if ((*is_bppc_implausible == 1) && (apps1_percent < 5.0 && apps2_percent < 5.0)){

		 *is_bppc_implausible = 0; // Implausibility resolved
	 }
	 if (*is_bppc_implausible == 1){
	 return false; // Implausibility
	}
	 else {
		 return true; // No Implausibility
	}
}




bool CheckOutOfRange(uint16_t value,uint16_t MIN_INPUT, uint16_t MAX_INPUT, uint8_t *is_out_of_range, uint32_t *out_of_range_time, uint32_t *ms_counter) {

    if (value < MIN_INPUT || value > MAX_INPUT)
    {
        if (!*is_out_of_range)
        {
            *out_of_range_time = *ms_counter;
            *is_out_of_range = 1;
       }

        else if ((*ms_counter - *out_of_range_time) >= HOLD_TIME_MS){
        	return true; // Implausibility confirmed
        }
    	return false; // still on time (No Implausibility)
    }
    else
    {
        *is_out_of_range = 0;
        return false;      //No Implausibility
    }
}





bool CheckImplausibilityAPPS(float value1, float value2, uint8_t *is_apps_implausible, uint32_t *apps_implausibility_time, uint32_t *ms_counter){


	if(abs(value1-value2) > 10.0)	//if the values differs by more than 10%
	{
		 // If this is the first time we've crossed the threshold
		if (!*is_apps_implausible)
		{
			*apps_implausibility_time = *ms_counter; 	// Store current time
			*is_apps_implausible = 1;
		}
		else if((*ms_counter - *apps_implausibility_time) >= HOLD_TIME_MS)
		{
			return true; // Implausibility confirmed
		}
		return false; // still on time
	}
	else
	{
		*is_apps_implausible = 0;
		return false;
	}
}


void Fault_Handler (bool apps1_out_of_range, bool apps2_out_of_range, bool bse_out_of_range, bool ImplausibilityAPPS, bool PlausibilityBrakePedal, float *apps1_percentage){

      if (apps1_out_of_range || apps2_out_of_range || ImplausibilityAPPS){

		 		   *apps1_percentage = 0;                    //cut engine throttle
		 	      HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3,GPIO_PIN_SET);	 //turn fault led apps

		 		     }

		 	   else{
		 		  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3,GPIO_PIN_RESET);
		 	   }



	   if (bse_out_of_range || !PlausibilityBrakePedal ){

		 		   *apps1_percentage = 0;                    //cut engine throttle
		 		  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12,GPIO_PIN_SET);	 //turn fault led bse

	    }

		 	   else{
		 		  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12,GPIO_PIN_RESET);
		 	   }



}

//float ReadSteering(ADC_HandleTypeDef *hadc){
//	float Steering_ack;
////	float Max_ack = 0;
////	float Min_ack = 0;
//	uint16_t Adc_input;
//	float Adc_volt=0;
//
//	// Read ADC value [0 - 16b]
//    HAL_ADC_Start(hadc);                     				// Start ADC
//    HAL_ADC_PollForConversion(hadc, HAL_MAX_DELAY);    	// Wait for conversion (timeout in ms)
//	  Adc_12b = HAL_ADC_GetValue(hadc);   					// Read converted value
//
//	// 16b value to Ack [rad]
//	Adc_volt = (3.3/65535)*(float)Adc_input;
//
//	uint16_t MIN_STEERING_LEFT  = (1.4/3.3)*65535.0;
//	uint16_t MIN_STEERING_RIGHT = (1.6/3.3)*65535.0;
//
//	// Input Limits [Max and Min]
//	if(Adc_volt > 1.65 || Adc_volt < 1.85)
//	{
//		Steering_ack = 0;
//	}
//
//	// Steering Left [-]
//	if(Adc_volt < 1.65)
//	{
//		Steering_ack = 0.55*(Adc_volt - 1.65) ;
//	}
//
//	// Steering Right [+]
//	if(Steering_ack > 1.85)
//	{
//		Steering_ack = 0.55*(Steering_ack - 1.85) ;
//	}
//	// Turns 16bit value from Sensor into Ackerman Angle [rad]
//	Steering_ack = 0.65*(Adc_input - SteeringNeutral_16b);
//	if(Steering_ack > -0.1 && Adc_volt < 1.85)
//	{
//		Steering_ack = 0;
//	}

//	return Steering_ack;
//}
//
//// Returns Ackerman Angle [Rad], [+]: Right Turn, [-]: Left Turn
//float ReadSteering(ADC_HandleTypeDef *hadc){
//	// Read ADC value [0 - 12b]
//	HAL_ADC_Start(hadc);                     				// Start ADC
//	HAL_ADC_PollForConversion(hadc, HAL_MAX_DELAY);    		// Wait for conversion (timeout in ms)
//	Adc_12b = HAL_ADC_GetValue(hadc);   					// Read converted value
//
//	float SteeringNeutral = 4096/2;
////	float MAX_STEERING_RANGE = 3.2*4095/3.3;
//	float MAX_ACK_RAD = 0.7;
//	int Steering_ack = MAX_ACK_RAD*((float)Adc_input - SteeringNeutral)/SteeringNeutral;
//
//
//	// Neutral
//	if(Steering_ack > -0.1 && Steering_ack < 0.1)
//	{
//		Steering_ack = 0;
//	}
//
//
//	return Steering_ack;
//}


//#define RPM_MAX_VEL 9000						// Max velocity in RPM
//#define TrackWidth	1.2							// [m]
//#define WheelBase	1.52						// [m]
//#define DIFF_CONST 	TrackWidth/(2*WheelBase)	//
//
//void Differential_RPM(uint16_t *RPM_ref, float Ack_rad){
//	float Wm_RPM[2];
//	int16_t apps =0;
//	float Wv_rpm;
//	float del_W;
//
//	// Takes APPS and turns into Wv_rpm (the desired velocity)
//	Wv_rpm = ( (float)(apps)/65535.0 )*RPM_MAX_VEL;
//
//    // Velocity Variation during turn
//    del_W= DIFF_CONST * tan(Ack_rad);
//
//    // Limits the variation to 20% of the original Speed
//    if(del_W > 0.2){
//    	del_W = 0.2;
//    }
//
//    // Calculate differential velocities [in RPM]
//    Wm_RPM[0]= Wv_rpm * ( 1 + del_W);
//    Wm_RPM[1]= Wv_rpm * ( 1 - del_W);
//
//    // Prevent Overflow
//    for(int i=0; i<2; i++)
//    {
//        if(Wm_RPM[i] > 65535 )
//        {
//        	Wm_RPM[i] = 65535;
//        }
//
//        RPM_ref[i] = (uint16_t)Wm_RPM;
//    }
//
//}
