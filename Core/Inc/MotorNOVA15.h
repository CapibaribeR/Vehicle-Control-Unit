/*
 * MotorNOVA15.h
 *
 *  Created on: May 14, 2025
 *      Author: Lucas
 */

#ifndef INC_MOTORNOVA15_H_
#define INC_MOTORNOVA15_H_

#include "stm32h7xx_hal.h"
#include <stdbool.h>


/*================================== COMMUNICATION PARAMETERS ==================================*/

#define CONTROLLER_TX_ID        0x101     // Controller 1 Id to Send [Hex]
#define CONTROLLER_RX_ID        0x102     // Controller 1 Id to Receive [Hex]

#define CONTROLLER_TX_ID_2      0x200     // Controller 2 Id to Send [Hex]
#define CONTROLLER_RX_ID_2      0x201     // Controller 2 Id to Receive [Hex]

#define BMS_DATA_1_ID           0x333
#define BMS_DATA_2_ID           0x340


#define CAN_DATA_SIZE           8         // Max of 8 bits for CAN 2.0

/*==================================== MOTOR PARAMETERS ====================================*/

#define MOTOR_POLE_PAIRS        15           //Number of Pole Pairs in the Motor
#define MAX_CURRENT_LIMIT       500          // Max Phase Current in the motor X10[A]
#define MAX_RPM_LIMIT           10000         // Max Velocity of the motor [RPM]
#define MAXPWM 					65535

// Temperature
#define MAX_TEMP_CONTROLLER      60         // Motor Controller Max temperature [°C]
#define MAX_TEMP_MOTOR           60         // Motor Max temperature [°C]
#define FAN_ON_TEMP              40
#define FAN_OFF_TEMP             35
#define PUMP_ON_TEMP              35
#define PUMP_OFF_TEMP             30

/*==================================== DIFFERENTIAL PARAMETERS ====================================*/

#define MAX_ACK_ANGLE_RAD       0.6904f                              // Maximum Ackermann angle (approx. ±40°)
#define DEADZONE_RAD            0.08f                                // Dead zone to avoid noise
#define TRACK_WIDTH             1.25f                                // [m] distance between rear wheels
#define WHEEL_BASE              1.6f                                 // [m] distance between front and rear axles
#define DIFF_CONST              (TRACK_WIDTH / (2.0f * WHEEL_BASE))  // Geometric differential factor
#define WHEEL_DIAMETER          0.5612f
#define REAR_SPROCKET_TEETH     76
#define FRONT_SPROCKET_TEETH    13
#define GEAR_RATIO              ((float)REAR_SPROCKET_TEETH / (float)FRONT_SPROCKET_TEETH)


/*==================================== FUNCTIONS ====================================*/

void Differential_RPM(uint16_t *PWM_ref, float steering_percentage, float apps_percentage, float DIFF_GAIN); // Set DIFF between Motors RPM
float speed_kmh(uint16_t motor_rpm1, uint16_t motor_rpm2);
void General_CAN_send (uint32_t *ms_counter, FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader, float DIFF_GAIN, float apps_percentage, float steering_percentage, float speed, int SD_key, int Mode_key, bool RTD);

void LogCANMotor();	// Logs Motor Data
void LogCANBMS();	// Logs bms Data
void LogCANBMS2();	// Logs bm2 Data



void CAN_Setup(FDCAN_TxHeaderTypeDef *TxHeader);
void Send_to_Controller(FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader,uint16_t PWM, uint8_t MotorNum);
void Temp_maintain(uint32_t *ms_counter, uint32_t *last_temp_check, uint8_t Temp_inv1, uint8_t Temp_inv2, uint8_t Temp_motor1, uint8_t Temp_motor2, int speed,uint8_t *temp_max_sys);
int  max(int a, int b);
float interpolate(float x, float x0, float y0, float x1, float y1);


float calmdown_krl(bool endurance_mode, float temp_motor_inverter, float temp_battery,float current_soc_percent, float min_cell_voltage);


#endif /* INC_MOTORNOVA15_H_ */
