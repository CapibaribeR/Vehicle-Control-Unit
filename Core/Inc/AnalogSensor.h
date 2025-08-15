/*
 * AnalogSensor.h
 *
 *  Created on: May 13, 2025
 *      Author: Lucas
 */

#ifndef ANALOGSENSOR_H_
#define ANALOGSENSOR_H_

#include "stm32h7xx_hal.h"
#include "adc.h"
#include <stdbool.h>


uint16_t ReadSensors(ADC_HandleTypeDef *hadc, int chanel);
float MapSensor2Percentage(uint16_t value,  uint16_t MIN_INPUT, uint16_t MAX_INPUT);
void Brake_light(float bse_maped);
bool CheckPlausibilityBrakePedal(float apps1_percent, float apps2_percent, float bse_percent, uint8_t *is_bppc_implausible);
bool CheckOutOfRange(uint16_t value,uint16_t MIN_INPUT, uint16_t MAX_INPUT, uint8_t *is_out_of_range, uint32_t *out_of_range_time, uint32_t *ms_counter);
bool CheckImplausibilityAPPS(float value1, float value2, uint8_t *is_apps_implausible, uint32_t *apps_implausibility_time, uint32_t *ms_counter);
void Fault_Handler (bool apps1_out_of_range, bool apps2_out_of_range, bool bse_out_of_range, bool ImplausibilityAPPS, bool PlausibilityBrakePedal, float *apps1_percentage);


//float ReadSteering(ADC_HandleTypeDef *hadc);
//void Differential_RPM(uint16_t *RPM_ref, float Ack_rad);



#endif /* ANALOGSENSOR_H_ */
