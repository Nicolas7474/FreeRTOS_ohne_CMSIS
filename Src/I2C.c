/*****************************************************************************
****				15/01/2026 ** I2C Driver - BARE METAL				   ***
****						POLLING and INTERRUPTS						   ***
**** 			(No DMA, since  I2C transactions are usually short)   	   ***
******************************************************************************/


/*****************************************************************************
 * Includes
 ****************************************************************************/
#include "main.h"
#include "myConfig.h"
#include "I2C.h"
#include "myTimers.h"


//Encapsulation: The I2C_Handle variables are marked static so the main application cannot accidentally modify the internal driver state
static I2C_Handle_t i2c1h;
static I2C_Handle_t i2c2h;

I2Cport_t hi2c1; // externe (redeclaration)
I2Cport_t hi2c2; //

BareM_StatusTypeDef BareM_Status_I2C; // variable for return value of functions

volatile int timeoutCount = 0; // count the number of iterations of the pulse timer (35ms) while the MCU is waiting the read time from sensor

/*********************************************************************
 * 	Function prototypes												 *
 *********************************************************************/

BareM_StatusTypeDef I2C1_Init(I2Cport_t *hI2C, int speedKhz) {

	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else if(hI2C == &hi2c2) { 	 // copy inside the functions if other IC2 ports are needed
		hi2c = &i2c2h;
		hi2c->Instance = I2C2;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	hi2c->Speed = speedKhz; // store Speed to be used in Bus_Recovery()

	// 0. Set timer3 to detect SDA low state Timeout // big timeout to allow larger sensors read time
	TIM3config(PULSE_ms(35));

	// 1. Enable the I2C & GPIO-B CLOCKS
	RCC->APB1ENR |= RCC_APB1ENR_I2C1EN; // Enable I2C CLOCK (1<<21)
	RCC->AHB1ENR |= (1<<1); //  Enable the GPIO-B CLOCK

	//2. Configure the I2C PINs for Alternate Functions
	GPIOB->MODER |= (2<<16) | (2<<18); // a) Select Alternate Function: Bits(17:16)=1:0 ->Alt Func for Pin PB8 (SCL); Bits(19:18)=1:0 ->Alt Func for Pin PB9 (SDA)
	GPIOB->OTYPER |= (1<<8) | (1<<9);  // b) Select Open Drain Output: Bit8=1, Bit9=1  output open drain
	GPIOB->OSPEEDR |= (3<<16) | (3<<18); // c) Select High SPEED for the PINs: Bits (17:16)= 1:1 --> High Speed for PIN PB8; Bits (19:18)= 1:1 --> High Speed for PIN PB9
	GPIOB->PUPDR &= ~(1<<16) & ~(1<<18); // d) Select no Pull-up no pull down (external resistors) for both the Pins: Bits (17:16)= 0:0 --> for PIN PB8; Bits (19:18)= 0:0 --> for PIN PB9
	GPIOB->AFR[1] |= (4<<0) | (4<<4); // e) Configure the Alternate Function in AFR Register: Bits (3:2:1:0) = 0:1:0:0 --> AF4 for pin PB8;  Bits (7:6:5:4) = 0:1:0:0 --> AF4 for pin PB9

	// 3. Reset the I2C
	hi2c->Instance->CR1 |= I2C_CR1_SWRST; // (1<<15) SWRST: Software reset
	hi2c->Instance->CR1 &= ~I2C_CR1_SWRST; //

	// 4. Program the peripheral input clock in I2C_CR2 Register in order to generate correct timings
	hi2c->Instance->CR2 |= (45<<0); // PCLK1 FREQUENCY in MHz / The min allowed freq is 2 MHz, the max freq is limited by the max APB freq (42 MHz) and cannot exceed 50 MHz (peripheral intrinsic max limit)

	// 5. Configure the clock control registers
	hi2c->Instance->CR1 &= ~I2C_CR1_PE; // The CCR register must be configured only when the I2C is disabled (PE = 0)
	float scl = 0;
	//scl = (speedKhz < 380) ? 45000 / (2*speedKhz) : 45000 / (3*speedKhz);
	// standard mode: CCR = 45.10e6 / (2 * speed)
	// fast mode, up to 400Khz: CCR = 45.10e6 / (3 * speed)
	//else { return BareM_Status_I2C = Bare_ERROR; }
	hi2c->Instance->CCR = (int)scl << 0;

	// 6. Configure the rise time register
	if(speedKhz < 200)	hi2c->Instance->TRISE = 46;  // in Sm mode, the max allowed SCL rise time is 1000ns -> TRISE = (1000ns / (1/45.10e6)ns)
	else hi2c->Instance->TRISE = 14;  // for 300ns

	// 7. Configure Priority of Interrupts in I2C and NVIC
	NVIC_SetPriority(I2C1_EV_IRQn, 6); // compatible with FreeRtos
	NVIC_EnableIRQ(I2C1_EV_IRQn); // STM32 specific Interrupt Number = 31 (position in Vector table)
	NVIC_SetPriority(I2C1_ER_IRQn, 6);
	NVIC_EnableIRQ(I2C1_ER_IRQn);// STM32 specific Interrupt Number = 32

	//8. Program the I2C_CR1 register to enable the peripheral
	hi2c->Instance->CR1 |= I2C_CR1_PE;  // Enable I2C (1<<0)

	return BareM_Status_I2C = Bare_OK;
}


BareM_StatusTypeDef I2C_Bus_Recovery(I2Cport_t *hI2C)  	// ne fonctionne plus, bloque le STM qd appelé si SDA est Low from slave !! see comments(1) on the bottom
{
	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else if(hI2C == &hi2c2) { 	 // copy inside the functions if other IC2 ports are needed
		hi2c = &i2c2h;
		hi2c->Instance = I2C2;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	// 1. Disable I2C peripheral
	hi2c->Instance->CR1 &= ~I2C_CR1_PE;
	// 2. Configure SCL (PB8) and SDA (PB9) as High-Speed Output Push-Pull
	GPIOB->MODER &= ~((2 << 16) | (2 << 18)); // set the bits to zero
	GPIOB->MODER |=  (1 << 16) | (1 << 18); // write 01 | 01
	GPIOB->OTYPER &= ~((1 << 8) | (1 << 9)); // Push-pull for recovery
	//3. Manual Clocking: Toggle SCL 9 times; a slave holding SDA low will eventually see these clocks and release SDA as it finishes its internal 8-bit buffer
	for (int i = 0; i < 9; i++) {
		GPIOB->BSRR = (1 << 8);      // SCL High
		Delay_us_TIM7(30); // Small delay high
		GPIOB->BSRR = (1 << (8+16)); // SCL Low
		Delay_us_TIM7(30);
	}
	// 4. Generate a manual STOP condition - SDA Low -> High while SCL is High
	GPIOB->BSRR = (1 << (9+16)); // SDA Low
	Delay_us_TIM7(30);
	GPIOB->BSRR = (1 << 8);      // SCL High
	Delay_us_TIM7(150);
	GPIOB->BSRR = (1 << 9);      // SDA High
	Delay_us_TIM7(50);

	// 5. Re-configure Pins back to Alternate Function (I2C)
	GPIOB->MODER &= ~((3 << 16) | (3 << 18));
	GPIOB->MODER |= (2<<16) | (2<<18);
	GPIOB->OTYPER |= (1<<8) | (1<<9); // Back to Open-Drain

	// 6. Reset
	RCC->AHB3RSTR |= RCC_APB1RSTR_I2C1RST; // This clears internal I2C state machines, aiding in bus hang recovery
	RCC->AHB3RSTR = 0; // or I2C_CR1_SWRST

	// 7. Re-enable I2C configuration
	// 4. Program the peripheral input clock in I2C_CR2 Register in order to generate correct timings
	hi2c->Instance->CR2 |= (45<<0); // PCLK1 FREQUENCY in MHz / The min allowed freq is 2 MHz, the max freq is limited by the max APB freq (42 MHz) and cannot exceed 50 MHz (peripheral intrinsic max limit)

	// 5. Configure the clock control registers
	hi2c->Instance->CR1 &= ~I2C_CR1_PE; // The CCR register must be configured only when the I2C is disabled (PE = 0)
	int speedKhz = hi2c->Speed; // get the Speed of the bus in Bus_Recovery()
	float scl = 0;
	if(speedKhz < 101) scl = 45000 / (2*speedKhz);  // standard mode: CCR = 45.10e6 / (2 * speed)
	else {
		scl = 45000 / (3*speedKhz); // duty cycle = 1/3 -> allow more time to detect the edges and to sample the signal
		hi2c->Instance->CCR |= (1 << 15); // F/S: master mode selection (1 = Fast mode)
	}
	hi2c->Instance->CCR |= (int)scl << 0;

	// 6. Configure the rise time register
	if(speedKhz < 101)	hi2c->Instance->TRISE = 46;  // in Sm mode, the max allowed SCL rise time is 1000ns -> TRISE = (1000ns / (1/45.10e6)ns)
	if(speedKhz > 100) hi2c->Instance->TRISE = 14;  // for 300ns
	if(speedKhz > 800) hi2c->Instance->TRISE = 6;  // for 120ns (who knows...)

	hi2c->Instance->CR1 |= I2C_CR1_PE; // Enable I2C
	Delay_us_TIM7(500);

	return BareM_Status_I2C = Bare_OK;
}

void startTimeout(void) {
	// Trigger a one-pulse mode timer every time a Start EV interrupt is fired (then check if the status of the transfer is not completed -> bus recovery)
	TIM3->CNT = 0; // Reset the counter
	TIM3->CR1 |= TIM_CR1_CEN; // CEN: Counter enable is cleared automatically in one-pulse mode, when an update event occurs.
}

// Update Interrupt Flag is set after one-pulse mode of 35ms - considering every case to discard a potential false timeout error
void TIM3_IRQHandler(void) { //

	if (TIM3->SR & TIM_SR_UIF) {

		TIM3->SR &= ~TIM_SR_UIF;  // clear the flag

		// 1. if the state of I2C is still busy after the time elapsed to wait/receive sensor data (which is 4 + 1 times the base delay period (35ms) = 175ms)
		// 2. or the I2C bus status is still on start or send slave address, we consider the slave or the master are stuck somewhere
		if(i2c1h.State == I2C_STATE_READY || i2c1h.State == I2C_STATE_ERROR) {
			timeoutCount = 0;
		}
		else if( ((timeoutCount > 3) && (I2C1->SR2 & I2C_SR2_BUSY))
				&& (i2c1h.State == I2C_STATE_READ_DATA || i2c1h.State == I2C_STATE_SEND_DATA)) {
			timeoutCount = 0;
			I2C_Bus_Recovery(&hi2c1);  // longer timeout delay (x5 base-time), in case the master is sending or receiving bulk of data
		}
		else if( (I2C1->SR2 & I2C_SR2_BUSY) && (i2c1h.State == I2C_STATE_SEND_ADDR || i2c1h.State == I2C_STATE_RESTART)) {
			timeoutCount = 0;
			I2C_Bus_Recovery(&hi2c1);  // base delay (35ms) in case the bus status is still on Start after 35ms
		}
		else if( (timeoutCount <= 3) && (i2c1h.State == I2C_STATE_READ_DATA || i2c1h.State == I2C_STATE_SEND_DATA) ) {
			timeoutCount++; 	// increment a counter to allow longer timeout while the master is still sending/receiving data
			startTimeout();
		}
		else {
			timeoutCount = 0;
		}
	}
}

/***************************************************************************************
****				15/01/2026 ** I2C MASTER Driver - BARE METAL				 	****
* Interrupt-based approach using Event Interrupt (I2C_EV) and Error Interrupt (I2C_ER) *
****************************************************************************************/

BareM_StatusTypeDef I2C_MasterTransmit_IT(I2Cport_t *hI2C, uint8_t slaveAddr, uint8_t *pData, uint32_t CmdSize, I2C_Callback_t callback)
{
	uint32_t timeout_counter = GetSysTick();
	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else if(hI2C == &hi2c2) { 	 // copy inside the functions if other IC2 ports are needed
		hi2c = &i2c2h;
		hi2c->Instance = I2C2;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	// before starting a master communication, it is good practice to check the if the bus is busy
	while(hi2c->State != I2C_STATE_READY && hi2c->State != I2C_STATE_ERROR){
		if (GetSysTick() - timeout_counter > 20) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}

	hi2c->RegBuff = pData; // Register address, command
	hi2c->LenTx = CmdSize;
	hi2c->CountTx = 0;
	hi2c->SlaveAddr = slaveAddr;
	hi2c->State = I2C_STATE_SEND_ADDR;
	hi2c->Function = MasterTransmit_IT;
	hi2c->Callback = callback; // Store the callback

	hi2c->Instance->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN; //  enable interrupts (events, buffer, errors)
	hi2c->Instance->CR1 |= I2C_CR1_START; // Trigger Start Bit Interrupt, the rest is handled in the ISR

	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 20) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}
	return BareM_Status_I2C = Bare_OK;
}

BareM_StatusTypeDef I2C_MasterReceive_IT(I2Cport_t *hI2C, uint8_t slaveAddr, uint8_t *pData, uint32_t CmdSize, uint8_t *RxBuffer, uint32_t DataSize, I2C_Callback_t callback)
{
	// this function process: send Slave Addr (write) + Register addr + Repeated Start + Slave Addr (read), then receive datas from slave
	uint32_t timeout_counter = GetSysTick();
	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	while(hi2c->State != I2C_STATE_READY && hi2c->State != I2C_STATE_ERROR) {
		if (GetSysTick() - timeout_counter > 1000) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}


	hi2c->RegBuff = pData; // Register address, command
	hi2c->RxBuff = RxBuffer;
	hi2c->LenTx = CmdSize;
	hi2c->CountTx = 0;
	hi2c->LenRx = DataSize;
	hi2c->CountRx = 0;
	hi2c->SlaveAddr = slaveAddr;
	hi2c->Function = MasterReceive_IT;
	hi2c->State = I2C_STATE_SEND_ADDR;
	hi2c->Callback = callback; // Store the callback

	hi2c->Instance->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN; // enable interrupts (events, buffer, errors)
	hi2c->Instance->CR1 |= I2C_CR1_ACK;
	hi2c->Instance->CR1 |= I2C_CR1_START; // Trigger Start Bit Interrupt, the rest is handled in the ISR

	/* Small delay allows the scheduler to breathe inside loops. This ensures that even if the I2C interrupt
	has a lower priority than the task, the interrupt can still fire during the "sleep" window.
	Never use a bare while(state != READY) in an RTOS task; it’s a recipe for a hang.*/
	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 1000) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}
	return BareM_Status_I2C = Bare_OK;
}


BareM_StatusTypeDef I2C_Mem_Write_IT(I2Cport_t *hI2C, uint16_t slaveAddr, uint16_t MemAddr, uint32_t MemAddrSize, uint8_t* pData, uint16_t Size)  // = HAL_I2C_Mem_Write_IT on bare Metal
{
	uint32_t timeout_counter = GetSysTick();
	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	if(hi2c->State == I2C_STATE_ERROR) hi2c->State = I2C_STATE_READY; // reset the unlock 'error' state

	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 20) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}

	hi2c->SlaveAddr   = slaveAddr;
	hi2c->MemAddr     = MemAddr;
	hi2c->MemAddrSize = MemAddrSize;
	hi2c->pBuff       = pData; //pData;
	hi2c->Size        = Size;
	hi2c->CountTx 	  = 0;
	hi2c->Function	  = MemWrite_IT;
	hi2c->State       = I2C_STATE_SEND_ADDR;

	hi2c->Instance->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN; // enable interrupts (events, buffer, errors)
	hi2c->Instance->CR2 &= ~I2C_CR2_ITBUFEN; // Buffer interrupt disable, TxE = 1 or RxNE = 1 does not generate any interrupt
	hi2c->Instance->CR1 |= I2C_CR1_ACK;
	hi2c->Instance->CR1 |= I2C_CR1_START;  // Trigger Start Bit Interrupt, the rest is handled in the ISR

	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 20) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}
	return BareM_Status_I2C = Bare_OK;
}

BareM_StatusTypeDef I2C_Mem_Read_IT(I2Cport_t *hI2C, uint16_t slaveAddr, uint16_t MemAddr, uint16_t MemAddrSize, uint8_t *pData, uint16_t Size)
{
	uint32_t timeout_counter = GetSysTick();
	I2C_Handle_t *hi2c; // pointer declaration to I2C_Handle_t struct

	if(hI2C == &hi2c1) {
		hi2c = &i2c1h; // points to i2c1_h
		hi2c->Instance = I2C1;
	}
	else { return BareM_Status_I2C = Bare_ERROR; }

	if(hi2c->State == I2C_STATE_ERROR) hi2c->State = I2C_STATE_READY; // reset the unlock 'error' state

	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 1000) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}


	//hi2c->test = 0;
	hi2c->SlaveAddr   = slaveAddr;
	hi2c->MemAddr     = MemAddr;
	hi2c->MemAddrSize = MemAddrSize;
	hi2c->CountRx	  = 0;
	hi2c->pBuff       = pData;
	hi2c->Size        = Size;
	hi2c->Function 	  = MemRead_IT;
	hi2c->State       = I2C_STATE_SEND_ADDR;

	hi2c->Instance->CR1 |= I2C_CR1_ACK; // Enable Acknowledgement
	hi2c->Instance->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN; // enable interrupts (events, errors)
	hi2c->Instance->CR1 |= I2C_CR1_START;   // Trigger Start Bit Interrupt, the rest is handled in the ISR


	while(hi2c->State != I2C_STATE_READY) {
		if (GetSysTick() - timeout_counter > 1000) {
			hi2c->State = I2C_STATE_ERROR;
			return BareM_Status_I2C = Bare_TIMEOUT;
		}
		vTaskDelay(1);	// Yield to other tasks for 1 tick to avoid "blocking busy-waiting"
	}
	return BareM_Status_I2C = Bare_OK;
}

I2C_State GetState_I2C(I2Cport_t *hI2C) {
	// Self explanatory function !
	I2C_Handle_t *hi2c;
	if(hI2C == &hi2c1)	hi2c = &i2c1h; // points to i2c1_
	if(hI2C == &hi2c2)	hi2c = &i2c2h;

	return hi2c->State;
}


// ************************ End of I2C Functions Definitions ******************************************************************************


void I2C1_EV_IRQHandler(void) {  	// I2C1 Events Interrupt Handler (defined in vector table in file startup_stm32f469nihx.s)

	uint32_t dummy; (void)dummy; // avoid the "variable set but not used" warning

	if(i2c1h.Function == MasterTransmit_IT || i2c1h.Function == MasterReceive_IT) 	// ISR handler for I2C1_MasterTransmit_IT or I2C1_MasterReceive_IT
	{
		// SB: Start Bit generated - cleared by sw by reading the SR1 register followed by writing the DR register, or by hw when PE = 0
		if (I2C1->SR1 & I2C_SR1_SB) {
			startTimeout(); // trigger timeout pulse timer
			if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_PROCESSING);
			if (i2c1h.State == I2C_STATE_SEND_ADDR) {
				I2C1->DR = i2c1h.SlaveAddr << 1;        // Write Address + Write Bit (0)
			}
			else if (i2c1h.State == I2C_STATE_RESTART) {
				I2C1->DR = (i2c1h.SlaveAddr << 1) | 1; // Write Address + Read Bit (1)
				i2c1h.State = I2C_STATE_READ_DATA; // at that point we are not yet receiving the datas but waiting (read time from sensor)
			}
		}
		// ADDR: Address sent
		else if (I2C1->SR1 & I2C_SR1_ADDR) {
			dummy = I2C1->SR1 | I2C1->SR2; // clear the ADDR flag by reading the SR1 and SR2
		}

		// TXE: Transmit Buffer Empty // send the datas to slave
		else if ((I2C1->SR1 & I2C_SR1_TXE) && (i2c1h.State == I2C_STATE_SEND_ADDR)) { // Interrupt TxE (Data Tx register empty), set when DR is empty in transmission.

			if (i2c1h.CountTx < i2c1h.LenTx) {
				I2C1->DR = i2c1h.RegBuff[i2c1h.CountTx++]; // Write command
			}
			else if (I2C1->SR1 & I2C_SR1_BTF) {	// BTF: Byte transfer finished (set in transmission when a new byte should be sent and DR has not been written yet (TxE = 1))
				// Stop after only writing to slave (ex: Soft Reset command)
				if (i2c1h.Function == MasterTransmit_IT) {
					I2C1->CR1 |= I2C_CR1_STOP;
					i2c1h.State = I2C_STATE_READY; // without this line: logically the frame stops at data write FE (with ACK and Stop), (while() wait in I2C_MasterReceive_IT)
					if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_TX_CMPLT);
				}
				// To read datas from slave
				else if (i2c1h.Function == MasterReceive_IT) {
					if (i2c1h.LenRx > 1)
						I2C1->CR1 |= I2C_CR1_ACK; // ACK enable (ACK returned after a byte is received) only if we want to receive more than 1 byte !
					i2c1h.State = I2C_STATE_RESTART; // Address + Read bit
					I2C1->CR1 |= I2C_CR1_START; // Restart - trigger Start Bit Interrupt
				}
			}
		}

		// RXNE: Receive Buffer Not Empty // receive the datas from slave
		else if ((I2C1->SR1 & I2C_SR1_RXNE) && (i2c1h.State == I2C_STATE_READ_DATA)) {  //

			i2c1h.RxBuff[i2c1h.CountRx++] = I2C1->DR;

			if (i2c1h.LenRx == 1) {
				I2C1->CR1 &= ~I2C_CR1_ACK; // NACK for single byte
				I2C1->CR1 |= I2C_CR1_STOP;
			}
			else if (i2c1h.CountRx == (i2c1h.LenRx - 1)) {
				I2C1->CR1 &= ~I2C_CR1_ACK; // I2C is buffered. By the time you read the (N−1) byte from the Data Register (DR),
				I2C1->CR1 |= I2C_CR1_STOP; //  the N (last) byte is already being shifted into the Shift Register.
				// You must clear the ACK bit and set the STOP bit while the (N−1) byte is still in the Shift Register, immediately after the (N−2) byte has been read.
			}
			else if (i2c1h.CountRx == i2c1h.LenRx) {
				i2c1h.Instance->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN); // Disable IT
				i2c1h.State = I2C_STATE_READY;
				if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_RX_CMPLT); //toggle PG6 (green)
			}
		}
	}

	else if(i2c1h.Function == MemWrite_IT)
	{
		// SB: Start condition sent
		if ((I2C1->SR1 & I2C_SR1_SB) && (i2c1h.State == I2C_STATE_SEND_ADDR)) {
			I2C1->DR = i2c1h.SlaveAddr << 1; // Send Address + Write bit
			startTimeout(); // trigger timeout pulse timer
		}

		// ADDR: Address sent and ACK received
		else if ((I2C1->SR1 & I2C_SR1_ADDR) && (i2c1h.State == I2C_STATE_SEND_ADDR)) {
			dummy = I2C1->SR1 | I2C1->SR2; // clear the ADDR flag by reading the SR1 and SR2
			i2c1h.State = I2C_STATE_SEND_DATA;
			i2c1h.Instance->CR2 |= I2C_CR2_ITBUFEN;   // Enable Buffer interrupt to know when TXE is empty - should trigger automatically a TXE interrupt

			if (i2c1h.MemAddrSize == 2) {
				I2C1->DR = (uint8_t)(i2c1h.MemAddr >> 8);  // Now send the Memory Address (MemAddr is uint16_t, MSB first for 16-bit) - no added (& 0xFF)
				i2c1h.MemAddrSize = 1; // Mark MSB as sent
			} else if (i2c1h.MemAddrSize == 1) {
				I2C1->DR = (uint8_t)(i2c1h.MemAddr); // & 0xFF not useful
				i2c1h.MemAddrSize = 0;
				i2c1h.State = I2C_STATE_SEND_DATA; // change the I2C State once the register address has been fully sent
			}
		}

		// I2C_CR2_ITBUFEN has just been set -> enter this condition after 1st byte of register address is sent (it can have a 2nd byte, or not)
		else if ((I2C1->SR1 & I2C_SR1_TXE) && (i2c1h.State == I2C_STATE_SEND_DATA)) { 		// TXE (Data Register Empty): Ready for next byte -
			if (i2c1h.MemAddrSize > 0) {
				I2C1->DR = (uint8_t)(i2c1h.MemAddr);  // If available, send remaining part of Memory Address - no added (& 0xFF)
				i2c1h.MemAddrSize = 0;
			} else if (i2c1h.CountTx  < i2c1h.Size) { // If no 2nd byte on register address, start sending Data Payload
				I2C1->DR = *i2c1h.pBuff++;
				i2c1h.CountTx++;
			}
		}

		// BTF (Byte Transfer Finished): Shift register empty - enters only when all data are sent: if CountTx == Size
		if ((I2C1->SR1 & I2C_SR1_BTF) && (i2c1h.CountTx == i2c1h.Size) && (i2c1h.State == I2C_STATE_SEND_DATA)) {
			I2C1->CR1 |= I2C_CR1_STOP;           // Generate STOP
			i2c1h.Instance->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN); // Disable interrupts
			i2c1h.State = I2C_STATE_READY;
			if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_RX_CMPLT); //
		}
	}


	else if(i2c1h.Function == MemRead_IT)
	{

		// Start Bit generated (SB) interrupt
		if (I2C1->SR1 & I2C_SR1_SB) {
			if (i2c1h.State == I2C_STATE_SEND_ADDR) {
				i2c1h.Instance->DR = (i2c1h.SlaveAddr << 1);  // Send Device Address with Write bit
			} else if (i2c1h.State == I2C_STATE_RESTART) {
				i2c1h.Instance->DR = (i2c1h.SlaveAddr << 1) | 1;   // Send Device Address with Read bit
			}
			startTimeout(); // trigger timeout pulse timer
		}

		// Address Sent (ADDR) interrupt
		if (I2C1->SR1 & I2C_SR1_ADDR) {
			dummy = I2C1->SR1 | I2C1->SR2; // clear the ADDR flag by reading the SR1 and SR2

			if (i2c1h.State == I2C_STATE_SEND_ADDR) {
				if (i2c1h.MemAddrSize == 2) {
					i2c1h.Instance->DR = (uint8_t)((i2c1h.MemAddr >> 8) & 0xFF);  // send the first byte of Memory Address we want to read from (MemAddr is uint16_t, MSB first for 16-bit)
					i2c1h.MemAddrSize = 1; // Mark MSB as sent
				} else {
					I2C1->DR = (uint8_t)(i2c1h.MemAddr & 0xFF); // Send the unique byte of memory address we want to read from (& 0xFF useful ??)
					i2c1h.MemAddrSize = 0;
					i2c1h.State = I2C_STATE_RESTART;
				}
				i2c1h.Instance->CR2 |= I2C_CR2_ITBUFEN;   // Enable Buffer interrupt to know when TXE is empty - should trigger automatically an interrupt ?
			}
			else if (i2c1h.State == I2C_STATE_RESTART) {
				i2c1h.State = I2C_STATE_READ_DATA;
				if (i2c1h.Size == 1) {
					i2c1h.Instance->CR1 &= ~I2C_CR1_ACK; // NACK for single byte
					i2c1h.Instance->CR1 |= I2C_CR1_STOP;
				}
			}
		}

		// Transmit Data Register Empty (TXE) - if needed, send remaining part of Memory Address
		else if ((I2C1->SR1 & I2C_SR1_TXE) && (i2c1h.State == I2C_STATE_SEND_ADDR)) {
			if (i2c1h.MemAddrSize > 0) {
				I2C1->DR = (uint8_t)(i2c1h.MemAddr & 0xFF);  //
				i2c1h.MemAddrSize = 0;
				i2c1h.State = I2C_STATE_RESTART;
			}
		}
		// Transmit Data Register Empty (TXE) - Used to trigger Restart
		else if ((I2C1->SR1 & I2C_SR1_TXE) && (i2c1h.State == I2C_STATE_RESTART)) {
			i2c1h.Instance->CR1 |= I2C_CR1_START;    // Generate Repeated Start

		}

		// Receive Data Register Not Empty (RXNE)
		else if (I2C1->SR1 & I2C_SR1_RXNE && i2c1h.State == I2C_STATE_READ_DATA) {
			i2c1h.pBuff[i2c1h.CountRx++] = i2c1h.Instance->DR; // get datas

			if (i2c1h.CountRx == i2c1h.Size - 1) {
				i2c1h.Instance->CR1 &= ~I2C_CR1_ACK; // Prepare NACK
				i2c1h.Instance->CR1 |= I2C_CR1_STOP; // Prepare STOP

			} else if (i2c1h.CountRx == i2c1h.Size) {

				i2c1h.Instance->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN); // Disable IT
				if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_RX_CMPLT); //toggle PG6 (green)

				i2c1h.State = I2C_STATE_READY;
			}
		}
	}
}



// The error Interrupt Handler is vital. If a slave doesn't acknowledge (NACK) or a bus error occurs, the hw will stay in a busy state forever unless you catch it here.
void I2C1_ER_IRQHandler(void) {

	// AF: Acknowledge Failure (Slave didn't respond)
	if (I2C1->SR1 & I2C_SR1_AF) {
		I2C1->SR1 &= ~I2C_SR1_AF;   // Clear flag
		I2C1->CR1 |= I2C_CR1_STOP;  // Generate STOP to release bus
		i2c1h.State = I2C_STATE_READY;
		if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_ERROR_AF);
	}
	// BERR: Bus Error (Misplaced Start/Stop)
	else if (I2C1->SR1 & I2C_SR1_BERR) {
		I2C1->SR1 &= ~I2C_SR1_BERR;
		i2c1h.State = I2C_STATE_READY;
		if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_ERROR_BERR);
	}
	// OVR: Overrun/Underrun (CPU too slow for the clock speed)
	else if (I2C1->SR1 & I2C_SR1_OVR) {
		I2C1->SR1 &= ~I2C_SR1_OVR;
		i2c1h.State = I2C_STATE_READY;
		if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_ERROR_OVR);
	}
	// ARLO: Arbitration lost (master mode)
	else if (I2C1->SR1 & I2C_SR1_ARLO) {
		I2C1->SR1 &= ~I2C_SR1_ARLO;
		i2c1h.State = I2C_STATE_READY;
		if (i2c1h.Callback) i2c1h.Callback(I2C1, I2C_EVENT_ERROR_ARLO);
	}
}



/***************************************************************************************
*****			15/01/2026 ** I2C MASTER Driver - POLLING 				 	  	********
*****				Polling (blocking-mode approach) 				  		    ********
****************************************************************************************/

void I2C1_Start (void)
{
	I2C1->CR1 |= I2C_CR1_ACK; // Enable the ACK (1<<10)
	I2C1->CR1 |= I2C_CR1_START; // 1. Send the START condition (1<<8)
	while (!(I2C1->SR1 & I2C_SR1_SB));  // 2. Wait for the SB ( Bit 0 in SR1) to set. This indicates that the start condition is generated (1<<0)
}

void I2C1_Address (uint8_t Address)
{
	I2C1->DR = Address;  // 1. Send the Slave Address to the DR Register
	while (!(I2C1->SR1 & I2C_SR1_ADDR)); // 2. Wait for the ADDR (bit 1 in SR1) to set. This indicates the end of address transmission (1<<1)
	uint8_t temp = I2C1->SR1 | I2C1->SR2; // 3. clear the ADDR by reading the SR1 and SR2
	(void)temp; // avoid the "variable set but not used" warning
}

void I2C1_Write (uint8_t data)
{
	while (!(I2C1->SR1 & I2C_SR1_TXE));  // 1. Wait for the TXE (bit 7 in SR1) to set. This indicates that the DR is empty (1<<7)
	I2C1->DR = data; // 2. Send the DATA to the DR Register
	while (!(I2C1->SR1 & I2C_SR1_BTF)); // 3. Wait for the BTF (Byte transfer finished, bit 2 in SR1) to set. This indicates the end of LAST DATA transmission (1<<2)
}

void I2C1_Stop (void)
{
	I2C1->CR1 |= I2C_CR1_STOP; // Stop I2C (1<<9)
}

void I2C1_WriteMulti (uint8_t *data, uint8_t size)
{
	while (!(I2C1->SR1 & I2C_SR1_TXE)); // 1. Wait for the TXE (bit 7 in SR1) to set. This indicates that the DR is empty (1<<7)
	while (size)
	{
		while (!(I2C1->SR1 & I2C_SR1_TXE)); // wait for TXE bit to set (1<<7)
		I2C1->DR = (uint32_t )*data++; // 2. Keep Sending DATA to the DR Register after performing the check if the TXE bit is set
		size--;
	}

	while (!(I2C1->SR1 & I2C_SR1_BTF)); // 3. Once the DATA transfer is complete, Wait for the BTF (bit 2 in SR1) to set. This indicates the end of LAST DATA transmission (1<<2)
}

void I2C1_Read (uint8_t Address, uint8_t *buffer, uint8_t size)
{
	/**** STEPS FOLLOWED  ************
1. If only 1 BYTE needs to be Read
	a) Write the slave Address, and wait for the ADDR bit (bit 1 in SR1) to be set
	b) the Acknowledge disable is made during EV6 (before ADDR flag is cleared) and the STOP condition generation is made after EV6
	c) Wait for the RXNE (Receive Buffer not Empty) bit to set
	d) Read the data from the DR

2. If Multiple BYTES needs to be read
  a) Write the slave Address, and wait for the ADDR bit (bit 1 in SR1) to be set
	b) Clear the ADDR bit by reading the SR1 and SR2 Registers
	c) Wait for the RXNE (Receive buffer not empty) bit to set
	d) Read the data from the DR
	e) Generate the Acknowlegment by settint the ACK (bit 10 in SR1)
	f) To generate the nonacknowledge pulse after the last received data byte, the ACK bit must be cleared just after reading the
		 second last data byte (after second last RxNE event)
	g) In order to generate the Stop/Restart condition, software must set the STOP/START bit
	   after reading the second last data byte (after the second last RxNE event)
	 */

	int remaining = size;

	/**** STEP 1 ****/
	if (size == 1)
	{
		/**** STEP 1-a ****/
		I2C1->DR = Address;  //  send the address
		while (!(I2C1->SR1 & I2C_SR1_ADDR));  // wait for ADDR bit to set (1<<1)

		/**** STEP 1-b ****/
		I2C1->CR1 &= ~I2C_CR1_ACK;  // clear the ACK bit (1<<10)
		uint8_t temp = I2C1->SR1 | I2C1->SR2;  // read SR1 and SR2 to clear the ADDR bit.... EV6 condition
		I2C1->CR1 |= I2C_CR1_STOP;  // Stop I2C (1<<9)
		(void)temp;

		/**** STEP 1-c ****/
		while (!(I2C1->SR1 & I2C_SR1_RXNE));  // wait for RxNE to set (1<<6)

		/**** STEP 1-d ****/
		buffer[size-remaining] = I2C1->DR;  // Read the data from the DATA REGISTER

	}

	/**** STEP 2 ****/
	else
	{
		/**** STEP 2-a ****/
		I2C1->DR = Address;  //  send the address
		while (!(I2C1->SR1 & I2C_SR1_ADDR));  // wait for ADDR bit to set (1<<1)

		/**** STEP 2-b ****/
		uint8_t temp = I2C1->SR1 | I2C1->SR2;  // read SR1 and SR2 to clear the ADDR bit
		(void)temp;

		while (remaining>2)
		{
			/**** STEP 2-c ****/
			while (!(I2C1->SR1 & I2C_SR1_RXNE));  // wait for RxNE to set (1<<6)

			/**** STEP 2-d ****/
			buffer[size-remaining] = I2C1->DR;  // copy the data into the buffer

			/**** STEP 2-e ****/
			I2C1->CR1 |= I2C_CR1_ACK;  // Set the ACK bit to Acknowledge the data received (1<<10)

			remaining--;
		}

		// Read the SECOND LAST BYTE
		while (!(I2C1->SR1 & I2C_SR1_RXNE));  // wait for RxNE to set (1<<6)
		buffer[size-remaining] = I2C1->DR;

		/**** STEP 2-f ****/
		I2C1->CR1 &= ~I2C_CR1_ACK;  // clear the ACK bit

		/**** STEP 2-g ****/
		I2C1->CR1 |= I2C_CR1_STOP;  // Stop I2C (1<<9)

		remaining--;

		// Read the Last BYTE
		while (!(I2C1->SR1 & (1<<6)));  // wait for RxNE to set (1<<6)
		buffer[size-remaining] = I2C1->DR;  // copy the data into the buffer
	}
}

// Comments(1)
// A robust driver usually includes a Timeout mechanism or a Bus Reset routine that toggles SCL manually.
// The solution is a Bus Recovery routine: we temporarily turn the I2C pins into standard GPIOs, manually "pump" the SCL line to force the slave to release
// SDA, and then switch back to I2C mode. This function is called at I2C_Init and whenever we detect the I2C_SR2_BUSY flag is stuck for too long.
// Toggle clock enough times to complete any incomplete transaction (ie. a minimum of 9 times) so that the master now has exclusive control of the data line,
// which is allowed to idle high, such that the final clock constitutes a stop bit (use 57 clock pulses, it doesn't matter. The stop bit is the important part)


