//**********************************************************************
// ** 15/01/2026 ** BARE METAL **  HTU21D on I2C interrupts - Library **
// *********************************************************************

// I2C Events I2C completed the read
typedef enum {
	I2C_NONE,
    I2C_RX_TEMP_CMPLT,
    I2C_RX_HYGRO_CMPLT,
	I2C_TX_CMPLT,
	I2C_PROCESSING
} I2C_Callback_Event_t;

// States
typedef enum {
    HTU21_OK = 0,
	HTU21_ERROR,
	HTU21_TIMEOUT,
	HTU21_CRC_ERROR
} HTU21_StatusTypeDef;


void HTU21D_Reset(void);
void HTU21D_Init(void);

uint8_t HTU21D_CheckCrc(uint8_t *data, uint8_t len, uint8_t checksum); // data = Rx buffer, len = nb of bytes, checksum = crc8 byte provided by the sensor

void Ask_HTU21D_Temp(uint8_t *Rxbuffer); // Rxbuffer = buffer receiving the sensor datas
void Ask_HTU21D_Hygro(uint8_t *Rxbuffer);

HTU21_StatusTypeDef Process_HTU21D_Temp(float *temperature, uint8_t *Rxbuffer); // temperature is not a global variable, so using a pointer to variable
HTU21_StatusTypeDef Process_HTU21D_Hygro(float *humidity, uint8_t *Rxbuffer);
// If you want to modify smthg in a funct and make the modification take effect in the calling funct, a pointer to the var in the calling func
// has to be passed. Otherwise, any changes made to the var in a funct are only local changes and does not affect the value of the var in the calling function.

I2C_Callback_Event_t Get_HTU21_Status(void);

/*******************************************************************
 **** 		I2C on BARE METAL POLLING (No interrupts) 			****
 *******************************************************************/

#include <stdint.h>

// Data Structures
typedef enum {
    SHT21_OK = 0,
    SHT21_ERROR,
    SHT21_TIMEOUT,
    SHT21_CRC_ERROR
} SHT21_StatusTypeDef;

// SHT21 Constants and Commands
#define HTU21_I2C_ADDR       	  (0x40)
#define SHT21_I2C_ADDRwrite       (0x80)
#define SHT21_I2C_ADDRread        (0x81)
#define SHT21_TRIG_TEMP_HOLD      0xE3
#define SHT21_TRIG_HUM_HOLD       0xE5
#define SHT21_TRIG_TEMP_NOHOLD    0xF3
#define SHT21_TRIG_HUM_NOHOLD     0xF5
#define SHT21_WRITE_USER_REG      0xE6
#define SHT21_READ_USER_REG       0xE7
#define SHT21_SOFT_RESET          0xFE

// Function Prototypes
SHT21_StatusTypeDef HTU21_Init(void);
SHT21_StatusTypeDef HTU21_SoftReset(void);

SHT21_StatusTypeDef HTU21_ReadUserRegister(uint8_t *value);
SHT21_StatusTypeDef HTU21_WriteUserRegister(uint8_t value);

SHT21_StatusTypeDef HTU21_ReadTemperature(float *temperature);
SHT21_StatusTypeDef HTU21_ReadHumidity(float *humidity);
