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

#define CONTROLLER_TX_ID        0x100     // Controller 1 Id to Send [Hex]
#define CONTROLLER_RX_ID        0x101     // Controller 1 Id to Receive [Hex]

#define CONTROLLER_TX_ID_2      0x200     // Controller 2 Id to Send [Hex]
#define CONTROLLER_RX_ID_2      0x201     // Controller 2 Id to Receive [Hex]

#define CAN_DATA_SIZE           8         // Max of 8 bits for CAN 2.0

/*==================================== MOTOR PARAMETERS ====================================*/

#define MOTOR_POLE_PAIRS        15           //Number of Pole Pairs in the Motor
#define MAX_CURRENT_LIMIT       500          // Max Phase Current in the motor X10[A]
#define MAX_RPM_LIMIT           9000         // Max Velocity of the motor [RPM]
#define MAXPWM 					65535

// Temperature
#define MAX_TEMP_CONTROLLER      80         // Motor Controller Max temperature [°C]
#define MAX_TEMP_MOTOR           80         // Motor Max temperature [°C]

/*==================================== DIFFERENTIAL PARAMETERS ====================================*/

#define MAX_ACK_ANGLE_RAD       0.6904f                              // Maximum Ackermann angle (approx. ±40°)
#define DEADZONE_RAD            0.08f                                // Dead zone to avoid noise
#define TRACK_WIDTH             1.25f                                // [m] distance between rear wheels
#define WHEEL_BASE              1.6f                                 // [m] distance between front and rear axles
#define DIFF_CONST              (TRACK_WIDTH / (2.0f * WHEEL_BASE))  // Geometric differential factor
#define WHEEL_DIAMETER          0.5612f
#define REAR_SPROCKET_TEETH     76
#define FRONT_SPROCKET_TEETH    13
#define GEAR_RATIO              (REAR_SPROCKET_TEETH / FRONT_SPROCKET_TEETH)


/*==================================== FUNCTIONS ====================================*/

void Differential_RPM(uint16_t *PWM_ref, float steering_percentage, float apps_percentage, float DIFF_GAIN); // Set DIFF between Motors RPM
float speed_kmh(uint16_t motor_rpm1, uint16_t motor_rpm2);
void CAN_DIff_Setup(FDCAN_TxHeaderTypeDef *TxHeader);
void Diff_CAN_send (FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader, uint8_t DIFF_LEVEL, float DIFF_GAIN, float apps_percentage, float steering_percentage, float speed);

void LogCANMotor();	// Logs Motor Data

void CAN_Motor_Setup(FDCAN_TxHeaderTypeDef *TxHeader);
void Send_to_Controller(FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader,uint16_t PWM, uint8_t MotorNum);

void CAN_General_Setup(FDCAN_TxHeaderTypeDef *TxHeader);
void General_CAN_send (FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *TxHeader,uint16_t *Raw_MotorData, uint8_t MotorNum);


#endif /* INC_MOTORNOVA15_H_ */
