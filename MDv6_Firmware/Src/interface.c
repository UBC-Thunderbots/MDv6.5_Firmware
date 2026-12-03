/**
 ******************************************************************************
 * @file    interface.c
 * @author  UBC Thunderbots
 * @brief   CAN interface for motor control commands and telemetry
 * 
 * This module implements a protocol for controlling the motor over CAN.
 * The master can send commands to set the target speed or torque, configure 
 * parameters, and select the type of telemetry response. The slave (this 
 * firmware) processes the commands and responds with telemetry data.
 *
 * Message layout (8 bytes):
 *
 *  [0]    OP    opcode (RX) or response type (TX)
 *  [1..4] DATA  payload (4 bytes)
 *  [5..7]       unused
 *
 ******************************************************************************
 */

#include "interface.h"

#include "stm32g4xx_hal.h"
#include "motorcontrol.h"

#include <stdbool.h>
#include <string.h>

/* External variables --------------------------------------------------------*/

extern FDCAN_HandleTypeDef hfdcan1; 

extern PID_Handle_t PIDSpeedHandle_M1;
extern PID_Handle_t PIDIqHandle_M1;
extern PID_Handle_t PIDIdHandle_M1;

/* Private variables ---------------------------------------------------------*/

ResponseType_t response_type;

bool motor_enabled;

/* Private function prototypes -----------------------------------------------*/

void ProcessCommand(const uint8_t *rx);
void SendResponse(void);

void ProcessCommand_SetTargetSpeed(const uint8_t *rx);
void ProcessCommand_SetTargetTorque(const uint8_t *rx);
void ProcessCommand_SetResponseType(const uint8_t *rx);
void ProcessCommand_SetPidTorqueKpKi(const uint8_t *rx);
void ProcessCommand_SetPidFluxKpKi(const uint8_t *rx);
void ProcessCommand_SetPidSpeedKpKi(const uint8_t *rx);

void WriteResponse_ResponseSpeedAndFaults(uint8_t *tx);
void WriteResponse_ResponseIqAndId(uint8_t *tx);
void WriteResponse_ResponseVqAndVd(uint8_t *tx);
void WriteResponse_ResponsePhaseCurrentAndVoltage(uint8_t *tx);
void WriteResponse_ResponseIqAndIqRef(uint8_t *tx);
void WriteResponse_ResponseIdAndIdRef(uint8_t *tx);
void WriteResponse_ResponseSpeedAndSpeedRef(uint8_t *tx);
void WriteResponse_ResponseMotorStatus(uint8_t *tx);

void SetMotorEnabled(bool enabled);

void JumpToBootloader(void);

/* Function implementations --------------------------------------------------*/

void Interface_Init(void)
{
  FDCAN_FilterTypeDef can_filter;
  can_filter.IdType = FDCAN_STANDARD_ID;
  can_filter.FilterType = FDCAN_FILTER_DUAL;
  can_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;

  can_filter.FilterIndex = 0;
  can_filter.FilterID1 = CAN_RX_ID;
  can_filter.FilterID2 = CAN_RX_ID;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter);

  can_filter.FilterIndex = 1;
  can_filter.FilterID1 = CAN_REBOOT_ID;
  can_filter.FilterID2 = CAN_REBOOT_ID;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter);
  
  // Ignore CAN frames that do not match any configured filter
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  
  HAL_FDCAN_Start(&hfdcan1);
  
  response_type = SPEED_AND_FAULTS;
  motor_enabled = false;
}

void Interface_Poll(void)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[MESSAGE_SIZE] = {0};
  
  if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) 
  {
    HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_header, rx_data);
    
    if (rx_header.Identifier == CAN_REBOOT_ID)
    {
      JumpToBootloader();
      return;
    }
    
    ProcessCommand(rx_data);
    SendResponse();
  }
} 

void ProcessCommand(const uint8_t *rx)
{
  switch ((Opcode_t)rx[0])
  {
    case NO_OP:
      break;
    case SET_TARGET_SPEED:
      ProcessCommand_SetTargetSpeed(rx);
      break;
    case SET_TARGET_TORQUE:
      ProcessCommand_SetTargetTorque(rx);
      break;
    case SET_RESPONSE_TYPE:
      ProcessCommand_SetResponseType(rx);
      break;
    case SET_PID_TORQUE_KP_KI:
      ProcessCommand_SetPidTorqueKpKi(rx);
      break;
    case SET_PID_FLUX_KP_KI:
      ProcessCommand_SetPidFluxKpKi(rx);
      break;
    case SET_PID_SPEED_KP_KI:
      ProcessCommand_SetPidSpeedKpKi(rx);
      break;
  }
}

void SendResponse(void)
{
  uint8_t tx_data[MESSAGE_SIZE] = {0};
  
  tx_data[0] = (uint8_t)response_type;
  
  switch (response_type)
  {
    case SPEED_AND_FAULTS:
      WriteResponse_ResponseSpeedAndFaults(tx_data);
      break;
    case IQ_AND_ID:
      WriteResponse_ResponseIqAndId(tx_data);
      break;
    case VQ_AND_VD:
      WriteResponse_ResponseVqAndVd(tx_data);
      break;
    case PHASE_CURRENT_AND_VOLTAGE:
      WriteResponse_ResponsePhaseCurrentAndVoltage(tx_data);
      break;
    case IQ_AND_IQ_REF:
      WriteResponse_ResponseIqAndIqRef(tx_data);
      break;
    case ID_AND_ID_REF:
      WriteResponse_ResponseIdAndIdRef(tx_data);
      break;
    case SPEED_AND_SPEED_REF:
      WriteResponse_ResponseSpeedAndSpeedRef(tx_data);
      break;
    case MOTOR_STATE:
      WriteResponse_ResponseMotorStatus(tx_data);
      break;
  }
  
  FDCAN_TxHeaderTypeDef tx_header;
  tx_header.Identifier = CAN_TX_ID;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0;

  HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_data);
}

/**
 * Processes the received command to update the target speed for 
 * the motor and start/stop the motor based on the enable flag.
 *
 *  +--------+---------------+-------+
 *  | Enable |     Speed     |       |
 *  +--------+---------------+-------+
 *      1        2       3       4    
 */
void ProcessCommand_SetTargetSpeed(const uint8_t *rx)
{
  const int16_t motor_target_speed = (int16_t)(((uint16_t)rx[2] << 8) | rx[3]);
  MC_ProgramSpeedRampMotor1_F((float)motor_target_speed, 0);
  SetMotorEnabled(rx[1] != 0);
}

/**
 * Processes the received command to update the target torque for
 * the motor and start/stop the motor based on the enable flag.
 *
 *  +--------+---------------+-------+
 *  | Enable |    Torque     |       |
 *  +--------+---------------+-------+
 *      1        2       3       4    
 */
void ProcessCommand_SetTargetTorque(const uint8_t *rx)
{
  const int16_t motor_target_torque = (int16_t)(((uint16_t)rx[2] << 8) | rx[3]);
  MC_ProgramTorqueRampMotor1(motor_target_torque, 0);
  SetMotorEnabled(rx[1] != 0);
}

/**
 * Processes the received command to update the type of response
 * that will be sent back to the master in subsequent transactions.
 *
 *  +--------+-----------------------+
 *  |  Type  |                       |
 *  +--------+-----------------------+
 *      1         2      3      4     
 */
void ProcessCommand_SetResponseType(const uint8_t *rx)
{
  response_type = (ResponseType_t)rx[1];
}

/**
 * Processes the received command to update the Kp and Ki
 * parameters for the torque (Iq) PID controller.
 *
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessCommand_SetPidTorqueKpKi(const uint8_t *rx)
{
  const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
  const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);

  PID_SetKP(&PIDIqHandle_M1, kp);
  PID_SetKI(&PIDIqHandle_M1, ki);
}

/**
 * Processes the received command to update the Kp and Ki
 * parameters for the flux (Id) PID controller.
 *
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessCommand_SetPidFluxKpKi(const uint8_t *rx)
{
  const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
  const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);

  PID_SetKP(&PIDIdHandle_M1, kp);
  PID_SetKI(&PIDIdHandle_M1, ki);
}

/**
 * Processes the received command to update the Kp and Ki
 * parameters for the speed PID controller.
 *
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessCommand_SetPidSpeedKpKi(const uint8_t *rx)
{
  const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
  const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);

  PID_SetKP(&PIDSpeedHandle_M1, kp);
  PID_SetKI(&PIDSpeedHandle_M1, ki);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current measured speed and motor faults.
 *
 *  +---------------+----------------+
 *  |  Speed (RPM)  |     Faults     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseSpeedAndFaults(uint8_t *tx)
{
  const int16_t motor_current_speed = (int16_t)MC_GetAverageMecSpeedMotor1_F();
  const int16_t motor_faults = MC_GetOccurredFaultsMotor1();

  tx[1] = (uint8_t)((motor_current_speed >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_current_speed & 0xFF);
  tx[3] = (uint8_t)((motor_faults >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_faults & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current Iq and Id values for the motor.
 *
 *  +---------------+----------------+
 *  |      Iq       |       Id       |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseIqAndId(uint8_t *tx)
{
  const qd_t motor_iqd = MC_GetIqdMotor1();

  tx[1] = (uint8_t)((motor_iqd.q >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_iqd.q & 0xFF);
  tx[3] = (uint8_t)((motor_iqd.d >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_iqd.d & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current Vq and Vd values for the motor.
 *
 *  +---------------+----------------+
 *  |      Vq       |       Vd       |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseVqAndVd(uint8_t *tx)
{
  const qd_t motor_vqd = MC_GetVqdMotor1();

  tx[1] = (uint8_t)((motor_vqd.q >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_vqd.q & 0xFF);
  tx[3] = (uint8_t)((motor_vqd.d >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_vqd.d & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * phase current and voltage amplitudes for the motor.
 *
 *  +---------------+----------------+
 *  | Phase Current |  Phase Voltage |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponsePhaseCurrentAndVoltage(uint8_t *tx)
{
  const int16_t motor_phase_current = MC_GetPhaseCurrentAmplitudeMotor1();
  const int16_t motor_phase_voltage = MC_GetPhaseVoltageAmplitudeMotor1();

  tx[1] = (uint8_t)((motor_phase_current >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_phase_current & 0xFF);
  tx[3] = (uint8_t)((motor_phase_voltage >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_phase_voltage & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current Iq and reference Iq values for the motor.
 *
 *  +---------------+----------------+
 *  |      Iq       |     Iq Ref     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseIqAndIqRef(uint8_t *tx)
{
  const qd_t motor_iqd = MC_GetIqdMotor1();
  const qd_t motor_iqd_ref = MC_GetIqdrefMotor1();

  tx[1] = (uint8_t)((motor_iqd.q >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_iqd.q & 0xFF);
  tx[3] = (uint8_t)((motor_iqd_ref.q >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_iqd_ref.q & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current Id and reference Id values for the motor.
 *
 *  +---------------+----------------+
 *  |      Id       |     Id Ref     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseIdAndIdRef(uint8_t *tx)
{
  const qd_t motor_iqd = MC_GetIqdMotor1();
  const qd_t motor_iqd_ref = MC_GetIqdrefMotor1();

  tx[1] = (uint8_t)((motor_iqd.d >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_iqd.d & 0xFF);
  tx[3] = (uint8_t)((motor_iqd_ref.d >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_iqd_ref.d & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current measured speed and reference speed in RPM.
 *
 *  +---------------+----------------+
 *  |     Speed     |    Speed Ref   |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void WriteResponse_ResponseSpeedAndSpeedRef(uint8_t *tx)
{
  const int16_t motor_speed = (int16_t)MC_GetAverageMecSpeedMotor1_F();
  const int16_t motor_speed_ref = (int16_t)MC_GetMecSpeedReferenceMotor1_F();

  tx[1] = (uint8_t)((motor_speed >> 8) & 0xFF);
  tx[2] = (uint8_t)(motor_speed & 0xFF);
  tx[3] = (uint8_t)((motor_speed_ref >> 8) & 0xFF);
  tx[4] = (uint8_t)(motor_speed_ref & 0xFF);
}

/**
 * Populates the response buffer with fields corresponding to the
 * current motor state and if motor is aligned.
 *
 *  +---------+---------+---------+---------+
 *  |  State  | Aligned |         |         |
 *  +---------+---------+---------+---------+
 *       1         2         3         4    
 */
void WriteResponse_ResponseMotorStatus(uint8_t *tx) {
  const uint8_t motor_state = (uint8_t)MC_GetSTMStateMotor1();
  const uint8_t motor_alignment_done_latch = EAC_IsAligned(&EncAlignCtrlM1);

  tx[1] = motor_state;
  tx[2] = motor_alignment_done_latch;
}

/**
 * Enables or disables the motor based on the provided flag.
 *
 * @param enabled Whether to enable or disable the motor.
 */
void SetMotorEnabled(bool enabled)
{
  if (enabled && !motor_enabled)
  {
    MC_StartMotor1();
  }
  else if (!enabled && motor_enabled)
  {
    MC_StopMotor1();
  }
  motor_enabled = enabled;
}

void JumpToBootloader(void)
{
  MC_StopMotor1();
  HAL_FDCAN_Stop(&hfdcan1);
  HAL_FDCAN_DeInit(&hfdcan1);
  NVIC_SystemReset();
}
