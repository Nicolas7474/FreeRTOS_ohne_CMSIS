#include <stdint.h>
#include "stm32f469xx.h"
#include "BareM_Def.h"

#define PULSE_ms(x)  (100 * x)

/*****************************************************************************
** Typedefs
******************************************************************************/

// Store the current function called
typedef enum {
	MasterTransmit_IT,
	MasterReceive_IT,
	MemWrite_IT,
	MemRead_IT
} I2C_Function_t;


// Current state of the I2C bus
typedef enum {
    I2C_STATE_READY,
	I2C_STATE_SEND_ADDR,
	I2C_STATE_RESTART,
	I2C_STATE_SEND_DATA,
	I2C_STATE_READ_DATA,
	I2C_STATE_ERROR,
} I2C_State;


// I2C Events for Callbacks - communicate with extern files
typedef enum {
    I2C_EVENT_TX_CMPLT,
    I2C_EVENT_RX_CMPLT,
	I2C_EVENT_PROCESSING,
    I2C_EVENT_ERROR_AF,
	I2C_EVENT_ERROR_BERR,
	I2C_EVENT_ERROR_OVR,
	I2C_EVENT_ERROR_ARLO
} I2C_Event_t;


// Define the function pointer type
typedef void (*I2C_Callback_t)(I2C_TypeDef *Instance, I2C_Event_t event); // This function pointer will store the address of the function you want to run once the transfer is complete

// Internal handle to track transfer progress (variables like I2C_Handle_t.State are modified inside an ISR so they are declared as volatile)
/* I2C Handle Structure */
typedef struct {
	I2C_TypeDef 		*Instance; // Ex I2C1, I2C2; typedef struct { __IO uint32_t CR1; __IO uint32_t DR; etc } I2C_TypeDef; #define I2C1  ((I2C_TypeDef *) I2C1_BASE) // on stm32f469xx.h
	uint8_t 			*RegBuff;
	uint8_t 			*RxBuff;
	uint8_t				*pBuff;
	uint16_t 			SlaveAddr;
	volatile uint32_t 	Size;
	uint16_t 			MemAddr;
	uint32_t 			MemAddrSize;
	uint32_t 			LenTx;
	volatile uint32_t 	CountTx;
	uint32_t 			LenRx;
	volatile uint32_t 	CountRx;
	I2C_Function_t 		Function;
	volatile I2C_State  State; 		// I2C_READY, I2C_BUSY_RX, etc
	int 				Speed;
	I2C_Callback_t 		Callback; // provides a callback function I2C_Callback() with 2 params: Instance (I2C1...) and event (I2C_EVENT_TX_CMPLT, etc)
} I2C_Handle_t;


typedef uint8_t I2Cport_t; // tinkering! typdef to pass empty public pointer variables as parameter to the I2C functions
extern I2Cport_t hi2c1;  // not passing the I2C_Handle_t Struct as parameter in the I2C functions, not to expose directly it to the Main (and other) files
extern I2Cport_t hi2c2; // public pointers with the same name as the original HAL functions

void I2C_Callback(I2C_TypeDef *Instance, I2C_Event_t event); // declaration of callback function (after transfer Rx, Tx or on Error)


//************************************************************************************
/* Public Functions Declarations  */

BareM_StatusTypeDef I2C1_Init(I2Cport_t *hI2C, int speedKhz);

BareM_StatusTypeDef I2C_Bus_Recovery(I2Cport_t *hI2C);

void startTimeout(void);

// **********************************************************************
// ** 15/01/2026 ** POLLING **  Non-interrupts functions declarations  **
// **********************************************************************
/* Public Functions Declarations  */

void I2C1_Start (void);

void I2C1_Write (uint8_t data);

void I2C1_Address (uint8_t Address);

void I2C1_Stop (void);

void I2C1_WriteMulti (uint8_t *data, uint8_t size);

void I2C1_Read (uint8_t Address, uint8_t *buffer, uint8_t size);


// *************************************************************
// ** 15/01/2026 ** BARE METAL **  I2C on interrupts 		  **
// *************************************************************
/* Public Functions Declarations */

BareM_StatusTypeDef I2C_MasterTransmit_IT(I2Cport_t *hI2C, uint8_t slaveAddr, uint8_t *pData, uint32_t size, I2C_Callback_t callback);

BareM_StatusTypeDef I2C_MasterReceive_IT(I2Cport_t *hI2C, uint8_t slaveAddr, uint8_t *pData, uint32_t CmdSize, uint8_t *RxBuffer, uint32_t DataSize, I2C_Callback_t callback);
//I2C port, slave address, register address/command(s), nb of cmds, data reception buffer, nb of bytes to receive, callback function

/*  Replicates HAL_I2C_Mem_Write_IT by managing the SB → ADDR → TXE → BTF sequence without blocking
	this function process: send Slave Addr (write) + Register addr + Repeated Start + Slave Addr (read), then receive datas from slave */
BareM_StatusTypeDef I2C_Mem_Write_IT(I2Cport_t *hI2C, uint16_t slaveAddr, uint16_t MemAddr, uint32_t MemAddrSize, uint8_t *pData, uint16_t Size);

BareM_StatusTypeDef I2C_Mem_Read_IT(I2Cport_t *hI2C, uint16_t slaveAddr, uint16_t MemAddr, uint16_t MemAddrSize, uint8_t *pData, uint16_t Size);

I2C_State GetState_I2C(I2Cport_t *hI2C);




