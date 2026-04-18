
#include <stdint.h>
#include <stdio.h>
#include <main.h>
#include "FreeRTOS.h"   // Must come first! Contains the kernel configuration.
#include "task.h"  // required for xTaskGetTickCount()
#include "myTimers.h"
#include "I2C.h"
#include "HTU21D.h"

uint8_t cmd; // can be an array pointer to pass multiple arguments


// ************************************************************************
// ** 16/01/2026 ** Sensor HTU21D on I2C interrupts - Library BARE METAL **
// ************************************************************************


I2C_Callback_Event_t I2C_Callback_Event = I2C_NONE;

void I2C_Callback(I2C_TypeDef *Instance, I2C_Event_t event) {

	if(Instance == I2C1) {
		if (event == I2C_EVENT_RX_CMPLT && cmd == SHT21_TRIG_TEMP_HOLD)
			I2C_Callback_Event = I2C_RX_TEMP_CMPLT;
		if (event == I2C_EVENT_RX_CMPLT && cmd == SHT21_TRIG_HUM_HOLD)
			I2C_Callback_Event = I2C_RX_HYGRO_CMPLT;
		if (event == I2C_EVENT_TX_CMPLT) {  	//TxbufferSent = 1;
			I2C_Callback_Event = I2C_TX_CMPLT;
		}
		if (event == I2C_EVENT_PROCESSING) {  	//TxbufferSent = 1;
			I2C_Callback_Event = I2C_PROCESSING;
		}
		if (event == I2C_EVENT_ERROR_AF) {
			//UART_Send_IT((uint8_t *)"AF ", 4);
			// Handle further the error (e.g., retry)
		}
		if (event == I2C_EVENT_ERROR_BERR) {
			//UART_Send_IT((uint8_t *)"BERR ", 6);
		}
		if (event == I2C_EVENT_ERROR_OVR) {
			//UART_Send_IT((uint8_t *)"OVR ", 5);
		}
		if (event == I2C_EVENT_ERROR_ARLO) {
			//UART_Send_IT((uint8_t *)"ARLO ", 6);
		}
	}
}

I2C_Callback_Event_t Get_HTU21_Status(void) { 	// getter function on main.c to avoid external variable
	return I2C_Callback_Event;
}

void HTU21D_Init(void) {
	HTU21D_Reset();
}

void HTU21D_Reset(void) {
	cmd = SHT21_SOFT_RESET;
	I2C_MasterTransmit_IT(&hi2c1, HTU21_I2C_ADDR, &cmd, 1, I2C_Callback); // (FE) The soft reset is recommended at start, takes less than 15ms
	NBdelay_ms(15); // i.e to be ready accepting commands from the MCU. No command should be sent before that time
}


void Ask_HTU21D_Temp(uint8_t *Rxbuffer) {
	cmd = SHT21_TRIG_TEMP_HOLD; // E3
	I2C_MasterReceive_IT(&hi2c1, HTU21_I2C_ADDR, &cmd, 1, Rxbuffer, 3, I2C_Callback);
}

void Ask_HTU21D_Hygro(uint8_t *Rxbuffer) {
	I2C_Callback_Event = I2C_NONE;
	cmd = SHT21_TRIG_HUM_HOLD ; // E5
	I2C_MasterReceive_IT(&hi2c1, HTU21_I2C_ADDR, &cmd, 1, Rxbuffer, 3, I2C_Callback);
}

HTU21_StatusTypeDef Process_HTU21D_Temp(float *temperatur, uint8_t *Rxbuffer) {
	I2C_Callback_Event = I2C_NONE;
	if(!HTU21D_CheckCrc(Rxbuffer, 2, Rxbuffer[2])) {
			//UART_Send_IT((uint8_t *)"CRC Temp failed ", 17);
			return HTU21_CRC_ERROR;
	}
	uint16_t raw = ((uint16_t)Rxbuffer[0] << 8) | Rxbuffer[1];
	raw &= ~0x0003;
	*temperatur = -46.85f + 175.72f * (float)raw / 65536.0f;
	return HTU21_OK;
}

HTU21_StatusTypeDef Process_HTU21D_Hygro(float *humidity, uint8_t *Rxbuffer) // float *humidity
{
	I2C_Callback_Event = I2C_NONE;
	if(!HTU21D_CheckCrc(Rxbuffer, 2, Rxbuffer[2])) {
		//UART_Send_IT((uint8_t *)"CRC Hygro failed ", 19);
		return HTU21_CRC_ERROR;
	}
	uint16_t raw = ((uint16_t)Rxbuffer[0] << 8) | Rxbuffer[1];
	raw &= ~0x0003;
	*humidity = -6.0f + 125.0f * (float)raw / 65536.0f;
	if (*humidity > 100.0f) *humidity = 100.0f;
	if (*humidity < 0.0f) *humidity = 0.0f;
	return HTU21_OK;
}




/************************************************************************
*** 16/01/2026 ** Sensor HTU21D on I2C POLLING - Library BARE METAL   ***
*************************************************************************/

uint16_t raw;

// Initialization
SHT21_StatusTypeDef HTU21_Init()
{
    //DEBUG_LOG("Initializing sensor...\r\n");
    SHT21_StatusTypeDef status = HTU21_SoftReset();

//    if (status == SHT21_OK)
//    	DEBUG_LOG("SHT21 initialized successfully.\r\n");
//    else
//    	DEBUG_LOG("SHT21 initialization failed.\r\n");
    return status;
}

// Soft Reset
SHT21_StatusTypeDef HTU21_SoftReset()
{
	// dummy address to wakeup the HTU21 (??)
    I2C1_Start();
    I2C1->DR = 0x22;  // because ADDR is not set after a NACK reception nowhile check

    I2C1_Start();
    I2C1_Address(SHT21_I2C_ADDRwrite);
    I2C1_Write (SHT21_SOFT_RESET); // #define SHT21_SOFT_RESET 0xFE
    I2C1_Stop();

   // while (!(I2C1->SR1 & I2C_SR1_AF)) ?

//    if (HAL_I2C_Master_Transmit(&SHT21_I2C, SHT21_I2C_ADDRwrite, &cmd, 1, 100) != HAL_OK) {
//    	//DEBUG_LOG("Soft reset failed (I2C error)\r\n");
//        return SHT21_ERROR;
//    }

    NBdelay_ms(20);
    //DEBUG_LOG("Soft reset done.\r\n");
    return SHT21_OK;
}

// Internal raw data reader
static SHT21_StatusTypeDef HTU21_ReadRaw(uint8_t cmd, uint16_t *raw)
{
	uint8_t data[3];

    //while (HAL_I2C_GetState(&SHT21_I2C) != HAL_I2C_STATE_READY);

		I2C1_Start ();
	    I2C1_Address (SHT21_I2C_ADDRwrite);
	    I2C1_Write (cmd); // SHT21_TRIG_TEMP_HOLD for temperature,
	    I2C1_Start ();
	    I2C1_Read (SHT21_I2C_ADDRread, data, 3); // after the last byte received, the master is done reading data and indicates this to the slave through a NACK.
	    I2C1_Stop();

    *raw = ((uint16_t)data[0] << 8) | data[1];
    *raw &= ~0x0003;  // Clear status bits
    return SHT21_OK;
}


// Temperature & Humidity
SHT21_StatusTypeDef HTU21_ReadTemperature(float *temperature)
{
	uint16_t raw;
	HTU21_ReadRaw(SHT21_TRIG_TEMP_HOLD, &raw);

//    SHT21_StatusTypeDef status = SHT21_ReadRaw(SHT21_TRIG_TEMP_HOLD, &raw);
//    if (status != SHT21_OK)
//        return status;

    *temperature = -46.85f + 175.72f * (float)raw / 65536.0f;
    //DEBUG_LOG("Temperature: %.2f C (raw: %u)\r\n", *temperature, raw);
    return SHT21_OK;
}


// ********** Common function *****************************************************

uint8_t HTU21D_CheckCrc(uint8_t *data, uint8_t len, uint8_t checksum)
{
    uint8_t crc = 0x00; // Polynomial x^8 + x^5 + x^4 + 1 = 0x31
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
        }
    }
    return (crc == checksum);
}
