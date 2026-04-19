#include <BareM_Def.h>
#include <stdint.h>

// States based on enum from HAL_SPI_StateTypeDef
typedef enum {
	SPI_RESET = 0,
    SPI_READY,
    SPI_BUSY,
	SPI_BUSY_RX,
	SPI_BUSY_TX,
	SPI_BUSY_TX_RX,
	SPI_ERROR,
    SPI_TIMEOUT,
} SPI_Status;

BareM_StatusTypeDef SPI1_Init(void);

void csLOW1(void);
void csHIGH1(void);
void csLOW2(void);
void csHIGH2(void);

// Mimic HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t Size, uint32_t Timeout);
BareM_StatusTypeDef SPI1_Transmit(uint8_t *data, uint32_t size, uint32_t timeout);

BareM_StatusTypeDef SPI1_Receive(uint8_t *data, uint32_t size, uint32_t timeout);

BareM_StatusTypeDef SPI1_Transmit_DMA(uint8_t *pData,uint32_t len);

BareM_StatusTypeDef SPI1_Receive_DMA(uint8_t *pData2, uint32_t len);

SPI_Status GetState_SPI1(void);



