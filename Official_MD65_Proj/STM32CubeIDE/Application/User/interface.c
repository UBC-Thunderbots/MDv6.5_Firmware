//for CAN communication interface


#include "interface.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h> //for memset

extern FDCAN_HandleTypeDef hfdcan1; //external
extern PID_Handle_t PIDIqHandle_M1;   // torque
extern PID_Handle_t PIDIdHandle_M1;   // flux
extern PID_Handle_t PIDSpeedHandle_M1; // speed

//setting state variables
static ResponseType_t response_type = SPEED_AND_FAULTS; //look in interface.h
static bool motor_enabled = false; 						//initial motor state!

//function prototypes

void ProcessRx_SetTargetSpeed(const uint8_t *rx);    //set target speed for motor
void ProcessRx_SetTargetTorque(const uint8_t *rx);	 //set target torque for motor
void ProcessRx_SetResponseType(const uint8_t *rx);	 //set response type of MD for subsequent transfers to master
void ProcessRx_SetPidTorqueKpKi(const uint8_t *rx);  //set kp and ki for TORQUE PID controller
void ProcessRx_SetPidFluxKpKi(const uint8_t *rx);	 //set kp and ki for FLUX PID controller
void ProcessRx_SetPidSpeedKpKi(const uint8_t *rx);   //set kp and ki for SPEED PID controller
void ProcessRx_ClearFaults(void);					 //acknowledge/clear motor faults
void sendResponse(const uint8_t *txData);			 //send response back accorcing to response_type
void configureResponse(void);
void setMotorEnabled(bool enabled);


void PopulateTx_ResponseSpeedAndFaults(uint8_t *tx);
void PopulateTx_ResponseIqAndId(uint8_t *tx);
void PopulateTx_ResponseVqAndVd(uint8_t *tx);
void PopulateTx_ResponsePhaseCurrentAndVoltage(uint8_t *tx);
void PopulateTx_ResponseIqAndIqRef(uint8_t *tx);
void PopulateTx_ResponseIdAndIdRef(uint8_t *tx);
void PopulateTx_ResponseSpeedAndSpeedRef(uint8_t *tx);


//initialize the communicaiton interface
void Interface_Init(void){

	//configure a filter
	//create a filter instance
	FDCAN_FilterTypeDef canFilter;
	canFilter.IdType = FDCAN_STANDARD_ID; //use standard message id protocll (11bits)
	canFilter.FilterIndex = 0;
	canFilter.FilterType = FDCAN_FILTER_DUAL;		//only accept exact message ids. not bit masking
	canFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;//put messafges into fifo0
	canFilter.FilterID1 = CAN_RX_ID;//asks for 2 arguements, whatever.
	canFilter.FilterID2 = CAN_RX_ID;
	//pass into filter configuring function
	HAL_FDCAN_ConfigFilter(&hfdcan1, &canFilter);

	//tells hardawre what to do with rejected can messages.
	//ignore everything not meant for this board.
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

	//start the CAN peripherla
	HAL_FDCAN_Start(&hfdcan1);

	// Set initial closed-loop speed control mode and 0 RPM target
//	MCI_SetSpeedMode(pMCI[M1]);
//	MC_ProgramSpeedRampMotor1_F(0.0f, 0U);
}


//polling goes here
void Interface_Poll(void){

	FDCAN_RxHeaderTypeDef rxHeader;  //create a header instance for message
	//FDCAN_TxHeaderTypeDef txHeader;
	uint8_t rxData[MSG_DATA_LENGTH]; //array for processing the data portion of the can mesaages


	
	//chekc recevie buffer. if greater than 1, than means message avaiable
	if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
		//retreive from fifo0
		HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rxHeader, rxData);
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
		//the first byte of the received payload (8 bytes total) is the opcode of message. the CAN message header is just ID, which determindes which board receives what message.
		//process the message based on OPCODE (do what OPCODE tells us to)

		//+-----------+--------+--------+--------+--------+--------+--------+--------+
		//| rxData[0] |  [1]   |  [2]   |  [3]   |  [4]   |  [5]   |  [6]   |  [7]   |
		//+-----------+--------+--------+--------+--------+--------+--------+--------+
		//|  OPCODE   |            4-Byte Command Payload          |  Unused (0x00)  |
		//+-----------+--------------------------------------------+-----------------+
		

		switch((Opcode_t)rxData[0]){
			case NO_OP:
				break;
			case SET_TARGET_SPEED:
				ProcessRx_SetTargetSpeed(rxData);
				break;
			case SET_TARGET_TORQUE:
				ProcessRx_SetTargetTorque(rxData);
				break;
			case SET_RESPONSE_TYPE:
				ProcessRx_SetResponseType(rxData);
				break;
			case SET_PID_TORQUE_KP_KI:
				ProcessRx_SetPidTorqueKpKi(rxData);
				break;
			case SET_PID_FLUX_KP_KI:
				ProcessRx_SetPidFluxKpKi(rxData);
				break;
			case SET_PID_SPEED_KP_KI:
				ProcessRx_SetPidSpeedKpKi(rxData);
				break;
			case CLEAR_FAULTS:
				ProcessRx_ClearFaults();
				break;
			default:
				break;
		}

		
		configureResponse();
		

	}
}

/**
 * Enables or disables the motor based on the provided flag.
 *
 * @param enabled Whether to enable or disable the motor.
 * @note before changing the state we will consider motor_enabled flag to make sure we don't restatrt the motor if it is already running or disable it if it is already disabled.
 */
void setMotorEnabled(bool enabled)
{
	if(enabled && !motor_enabled)
	{
		if (MC_StartMotor1())
		{
			motor_enabled = true;
		}
	}
	else if(!enabled && motor_enabled)
	{
		MC_StopMotor1();
		motor_enabled = false;
	}
}


/**
 * Process the Set Target Speed command.
 *
 * @param rx Data array containing the command.
 *  +--------+---------------+-------+
 *  | Enable |     Speed     |       |
 *  +--------+---------------+-------+
 *      1        2       3       4    
 */
void ProcessRx_SetTargetSpeed(const uint8_t *rx)
{
	/**
	we recive the speed in two bytes. rx[2] is the first byte and rx[3] is the second byte. as result we need to glue them
	together to get the int16_t value. we do this by using bitwise left shift and bitwise OR operators. after that convert them to the a single signed integer. 
	 */
	const int16_t motor_target_speed = (int16_t)(((uint16_t)rx[2] << 8) | rx[3]);
//	MCI_SetSpeedMode(pMCI[M1]);
	MC_ProgramSpeedRampMotor1_F((float)motor_target_speed, 0);
	setMotorEnabled(rx[1] != 0); // it will enable for any non-zero value in rx[1] and disable for zero value.
}


/**
 * Processes set the target torque for
 * the motor and start/stop the motor based on the enable flag.
 *
 *  +--------+---------------+-------+
 *  | Enable |    Torque     |       |
 *  +--------+---------------+-------+
 *      1        2       3       4    
 */
void ProcessRx_SetTargetTorque(const uint8_t *rx)
{
  const int16_t motor_target_torque = (int16_t)(((uint16_t)rx[2] << 8) | rx[3]);
  MC_ProgramTorqueRampMotor1(motor_target_torque, 0);
  setMotorEnabled(rx[1] != 0);
}


/**
 * Processes the response type command.
 *
 *  +--------+---------------+-------+
 *  | Type   |                       |
 *  +--------+---------------+-------+
 *      1        2       3       4    
 */

void ProcessRx_SetResponseType(const uint8_t *rx)
{
	response_type = (ResponseType_t)rx[1];
}


/**
 * Processes the PID Torque Kp Ki command.
 *	Kp send as two bytes in rx[1] and rx[2]. Ki send as two bytes in rx[3] and rx[4].
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessRx_SetPidTorqueKpKi(const uint8_t *rx)
{
	const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
	const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);
	PID_SetKP(&PIDIqHandle_M1, kp);
	PID_SetKI(&PIDIqHandle_M1, ki);
}


/**
 * Processes the PID Speed Kp and Ki
 * parameters for the speed PID controller.
 *
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessRx_SetPidSpeedKpKi(const uint8_t *rx)
{
  const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
  const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);

  PID_SetKP(&PIDSpeedHandle_M1, kp);
  PID_SetKI(&PIDSpeedHandle_M1, ki);
}

/**
 * Processes the PID Flux Kp and Ki
 * parameters for the flux PID controller.
 *
 *  +----------------+---------------+
 *  |       Kp       |       Ki      |
 *  +----------------+---------------+
 *      1       2        3       4    
 */

void ProcessRx_SetPidFluxKpKi(const uint8_t *rx)
{
	const int16_t kp = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
	const int16_t ki = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);
	PID_SetKP(&PIDIdHandle_M1, kp);
	PID_SetKI(&PIDIdHandle_M1, ki);
}

/**
 * Processes the Clear Faults command (acknowledges/clears motor faults).
 *
 *  +----------------+---------------+
 *  |                |               |
 *  +----------------+---------------+
 *      1       2        3       4    
 */
void ProcessRx_ClearFaults(void)
{
	MC_AcknowledgeFaultMotor1();
}

void sendResponse(const uint8_t *txData)
{
	FDCAN_TxHeaderTypeDef txHeader;
	txHeader.Identifier = CAN_TX_ID;
	txHeader.IdType = FDCAN_STANDARD_ID;
	txHeader.TxFrameType = FDCAN_DATA_FRAME;
	txHeader.DataLength = FDCAN_DLC_BYTES_8;
	txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	txHeader.BitRateSwitch = FDCAN_BRS_OFF;
	txHeader.FDFormat = FDCAN_CLASSIC_CAN;
	txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	txHeader.MessageMarker = 0;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &txHeader, (uint8_t *)txData);

}

/*

+---------------+--------+--------+--------+--------+--------+--------+--------+
|   txData[0]   |  [1]   |  [2]   |  [3]   |  [4]   |  [5]   |  [6]   |  [7]   |
+---------------+--------+--------+--------+--------+--------+--------+--------+
| response_type | Val1 H | Val1 L | Val2 H | Val2 L |       0x00 (Unused)      |
+---------------+--------+--------+--------+--------+--------------------------+

*/
void configureResponse(void)
{
	uint8_t txData[MSG_DATA_LENGTH];
	memset(txData, 0, MSG_DATA_LENGTH);
	txData[0] = (uint8_t)response_type;

	switch(response_type)
	{
		case SPEED_AND_FAULTS:
			PopulateTx_ResponseSpeedAndFaults(txData);
			break;
		case IQ_AND_ID:
			PopulateTx_ResponseIqAndId(txData);
			break;
		case VQ_AND_VD:
			PopulateTx_ResponseVqAndVd(txData);
			break;
		case PHASE_CURRENT_AND_VOLTAGE:
			PopulateTx_ResponsePhaseCurrentAndVoltage(txData);
			break;
		case IQ_AND_IQ_REF:
			PopulateTx_ResponseIqAndIqRef(txData);
			break;
		case ID_AND_ID_REF:
			PopulateTx_ResponseIdAndIdRef(txData);
			break;
		case SPEED_AND_SPEED_REF:
			PopulateTx_ResponseSpeedAndSpeedRef(txData);
			break;
		default:
			break;
	}

	sendResponse(txData);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current measured speed and motor faults.
 *
 *  +---------------+----------------+
 *  |  Speed (RPM)  |     Faults     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseSpeedAndFaults(uint8_t *tx)
{
	const int16_t motor_current_speed = (int16_t)MC_GetAverageMecSpeedMotor1_F();
	const int16_t motor_faults = MC_GetOccurredFaultsMotor1();

	tx[1] = (uint8_t)((motor_current_speed >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_current_speed & 0xFF);
	tx[3] = (uint8_t)((motor_faults >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_faults & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current Iq and Id values for the motor.
 *
 *  +---------------+----------------+
 *  |      Iq       |       Id       |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseIqAndId(uint8_t *tx)
{
	const qd_t motor_iqd = MC_GetIqdMotor1();

	tx[1] = (uint8_t)((motor_iqd.q >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_iqd.q & 0xFF);
	tx[3] = (uint8_t)((motor_iqd.d >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_iqd.d & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current Vq and Vd values for the motor.
 *
 *  +---------------+----------------+
 *  |      Vq       |       Vd       |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseVqAndVd(uint8_t *tx)
{
	const qd_t motor_vqd = MC_GetVqdMotor1();

	tx[1] = (uint8_t)((motor_vqd.q >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_vqd.q & 0xFF);
	tx[3] = (uint8_t)((motor_vqd.d >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_vqd.d & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * phase current and voltage amplitudes for the motor.
 *
 *  +---------------+----------------+
 *  | Phase Current |  Phase Voltage |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponsePhaseCurrentAndVoltage(uint8_t *tx)
{
	const int16_t motor_phase_current = MC_GetPhaseCurrentAmplitudeMotor1();
	const int16_t motor_phase_voltage = MC_GetPhaseVoltageAmplitudeMotor1();

	tx[1] = (uint8_t)((motor_phase_current >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_phase_current & 0xFF);
	tx[3] = (uint8_t)((motor_phase_voltage >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_phase_voltage & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current Iq and reference Iq values for the motor.
 *
 *  +---------------+----------------+
 *  |      Iq       |     Iq Ref     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseIqAndIqRef(uint8_t *tx)
{
	const qd_t motor_iqd = MC_GetIqdMotor1();
	const qd_t motor_iqd_ref = MC_GetIqdrefMotor1();

	tx[1] = (uint8_t)((motor_iqd.q >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_iqd.q & 0xFF);
	tx[3] = (uint8_t)((motor_iqd_ref.q >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_iqd_ref.q & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current Id and reference Id values for the motor.
 *
 *  +---------------+----------------+
 *  |      Id       |     Id Ref     |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseIdAndIdRef(uint8_t *tx)
{
	const qd_t motor_iqd = MC_GetIqdMotor1();
	const qd_t motor_iqd_ref = MC_GetIqdrefMotor1();

	tx[1] = (uint8_t)((motor_iqd.d >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_iqd.d & 0xFF);
	tx[3] = (uint8_t)((motor_iqd_ref.d >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_iqd_ref.d & 0xFF);
}

/**
 * Populates the TX buffer with fields corresponding to the
 * current measured speed and reference speed in RPM.
 *
 *  +---------------+----------------+
 *  |     Speed     |    Speed Ref   |
 *  +---------------+----------------+
 *      1       2        3      4     
 */
void PopulateTx_ResponseSpeedAndSpeedRef(uint8_t *tx)
{
	const int16_t motor_speed = (int16_t)MC_GetAverageMecSpeedMotor1_F();
	const int16_t motor_speed_ref = (int16_t)MC_GetMecSpeedReferenceMotor1_F();

	tx[1] = (uint8_t)((motor_speed >> 8) & 0xFF);
	tx[2] = (uint8_t)(motor_speed & 0xFF);
	tx[3] = (uint8_t)((motor_speed_ref >> 8) & 0xFF);
	tx[4] = (uint8_t)(motor_speed_ref & 0xFF);
}
