/* Bare-metal Test with ADC1
 * two 10K Pots ch. 9 & 19 with DMA and chip temp. sensor, Vbat, VRefInt ch. 17 & 18 Triggered by TIM2 */

#include <stdint.h>
#include "stm32f4xx.h"
#include "myFirst_adc.h"
#include "myTimers.h"

void ADC1_Base_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;     		  // Enable ADC1 Clock
    ADC->CCR |= ADC_CCR_ADCPRE_0 | ADC_CCR_ADCPRE_1;  // Set Prescaler to /8 (Common for all ADC1/2/3)
    ADC1->CR2 |= ADC_CR2_ADON;    // Enable ADC1 Power
    ADC1->CR1 |= ADC_CR1_SCAN;    // Enable Scan Mode (Required if you ever use more than 1 channel)
}

void ADC1_InternalSensors_Init(void) {

    ADC->CCR |= ADC_CCR_TSVREFE; // Enable the internal temperature/Vref connections
    ADC1->JSQR = (1 << ADC_JSQR_JL_Pos) | (18 << 10) | (17 << 15);  // Configure Injected Sequence: 2 conversions (JSQ3 = Channel 18 (Temp), JSQ4 = Channel 17 (Vref))
    ADC1->SMPR1 |= (7 << 24) | (7 << 21); // Set long sampling time for internal sensors (very high Z) (Ch 18 and 17 -> 480 cycles)
    ADC1->CR2 |= (1 << 20) | (3 << 16); //Setup hardware trigger (TIM2) or leave for Software Trigger (JEXTEN rising edge, JEXTSEL = TIM2_TRGO)
}

void ADC1_Potentiometers_DMA_Init(uint32_t srcAdd, uint32_t destAdd, uint8_t size) {
    // 1. Enable GPIO Clocks and DMA2 Clock
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_DMA2EN;

    // 2. Configure Pins to Analog (PB1, PC2)
    GPIOB->MODER |= (3 << GPIO_MODER_MODER1_Pos);
    GPIOC->MODER |= (3 << GPIO_MODER_MODER2_Pos);

    // 3. Configure Regular Sequence: 2 conversions (Ch 9 then Ch 12)
    ADC1->SQR1 |= (1 << ADC_SQR1_L_Pos);
    ADC1->SQR3 = (9 << 0) | (12 << 5);
    ADC1->SMPR2 |= (7 << 27); // Ch 9 -> 480 cycles
    ADC1->SMPR1 |= (7 << 6);  // Ch 12 -> 480 cycles

    // 4. Configure DMA2 Stream 0
    DMA2_Stream0->CR &= ~DMA_SxCR_EN;
    while(DMA2_Stream0->CR & DMA_SxCR_EN);
    DMA2_Stream0->PAR  = srcAdd;
    DMA2_Stream0->M0AR = destAdd;
    DMA2_Stream0->NDTR = size; // Two pots
    // CIRC, MINC, PSIZE=16bit, MSIZE=16bit, Channel 0
    DMA2_Stream0->CR = DMA_SxCR_CIRC | DMA_SxCR_MINC | (1 << 13) | (1 << 11) | DMA_SxCR_EN;

    // 5. Link ADC to DMA and Start
    ADC1->CR2 |= ADC_CR2_DMA | ADC_CR2_DDS | ADC_CR2_CONT;
    ADC1->CR2 |= ADC_CR2_SWSTART;
}

//void ADC_Init(uint32_t srcAdd, uint32_t destAdd, uint16_t size)
//{
//	// RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;    // enable GPIOB Clock and enable the DMA2 Clock
//	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | (1<<22); // enable GPIOC Clock
//	RCC->APB2ENR |= RCC_APB2ENR_ADC1EN; // enable ADC1 clock
//	GPIOB->MODER |= GPIO_MODER_MODER1;  // set PB1 to analog mode (PB1 other functions -> ADC12_IN9 - is tied to ADC1)
//	GPIOC->MODER |= GPIO_MODER_MODER2;  // set PC2 to analog mode (ADC123_IN12 is tied to ADC1)
//
//	ADC->CCR |= ADC_CCR_ADCPRE 		// Set Prescaler to /8 (APB2(90MHz) / 8 = 11.25MHz ADC clock). The clock is common for all the ADCs.
//			 |  ADC_CCR_TSVREFE;  // Temperature sensor and VREFINT enable (VBATE must be disabled when TSVREFE is set. If both bits are set, only the VBAT conversion is performed)
//
//	ADC1->CR2 = 0; // disable the adc
//	ADC1->CR2 |= (1 << 1) // set to 1 for continuous conversion
//			  | (1 << 10) // 1: The EOC bit is set at the end of each regular conversion. Overrun detection is enabled.
//			  | (1 << 9) //  DMA Disable Selection: DMA requests are issued as long as data are converted and DMA=1 (keep DMA req flowing)
//	 	 	  | (1 << 20) // JEXTEN: External trigger enable for injected channels. 01: Trigger detection on the rising edge
//			  | (0x3 << ADC_CR2_JEXTSEL_Pos); // TIM2_TRGO for Injected channels is value 3 (tim2_trgo event)
//	ADC1->CR2 &= ~(1 << 11); // Right alignment of data bits, ensures that the 12-bit conversion result (0-4095) is stored in the lower 12 bits of the 16-bit data register. Bits 12-15 are filled with zeros, making it ideal for directly using the value in calculations without needing to shift bit
//
//	ADC1->CR1 |= (1 << 8) | (1 << 10); // SCAN mode enabled, necessary in case of Multiple Channels, the inputs selected through the ADC_SQRx or ADC_JSQRx registers are converted.
//	ADC1->CR1 &= ~(3 << 24) // 12bit resolution
//			  & ~(1 << 10); // To use triggered injection, the JAUTO bit must be cleared
//
//	ADC1->SQR1 |= (1 << 20); // Set number of conversions projected (L[3:0] 0b0001) -> 2 conversions
//	ADC1->SQR3 &= ~(0x3FFFFFFF); // Clear whole 1st 30bits in register
//	ADC1->SQR3 |= (9 << 0)|(12 << 5); // These bits represent the position of the channel nb (9, 12) assigned in the regular sequence to be converted
//
//	// 2 conversions in injected group, channel 18 (temp sensor & Vbat) and channel 17 (VRefInt, +1.21V)
//	// !! When JL=0 (1 injected conversion in the sequencer), the ADC converts only JSQ4 channel
//	ADC1->JSQR = (1 << 20) | (18 << 10) | (17 << 15); // Use = instead of |=
//
//	ADC1->SMPR1 |= (7 << 6) | (7 << 24) | (7 << 21); // Sampling rate 480 cycles (max val); (1/11.25Mhz = 22ns) * 480 = 42us (23Khz) for channels 12, 17, 18
//	ADC1->SMPR2 |= (7 << 27); // Channel 9 -> 480 cycles (SMPR2 handles ch. 0-9, SMPR1 handles ch. 10-18)
//
//	ADC1->CR1 |= ADC_CR1_OVRIE; // Enable Overrun interrupt
//	// ADC1->CR1 |= ADC_CR1_EOCIE; // Enable End of Conversion interrupt
//	NVIC_SetPriority(ADC_IRQn, 0);
//	NVIC_EnableIRQ(ADC_IRQn);   // Enable the ADC interrupt line
//
//	// DMA Init
//	DMA2_Stream0->CR &= ~(1<<0); // Ensure DMA is off before config
//	while(DMA2_Stream0->CR & (1<<0));
//	DMA2_Stream0->CR &= ~(3<<6) & ~(7<<25) ; // Select the Data Direction (Peripheral to memory) and Channel 0 is selected for the stream
//	DMA2_Stream0->CR |= (1<<8)|(1<<10)|(1<<11)|(1<<13); // Set Circular mode(CIRC), Enable Memory Address Increment(MINC), PSIZE=01, MSIZE=01, 16 bit data size
//	DMA2_Stream0->PAR = srcAdd;  // Source address is peripheral address
//	DMA2_Stream0->M0AR = destAdd;  // Destination Address is memory address
//	DMA2_Stream0->NDTR = size;   // Set the size of the transfer
//	DMA2_Stream0->CR |= (1<<0);  // Enable the DMA Stream
//
//	ADC1->CR2 |= (1<<0) | (1<<8); // enable the ADC (ADON=1 the 1st time wakes up the ADC from Power-down mode) and Enable DMA for ADC
//
//	Delay_us_TIM7(1000); // Wait for ADC to stabilize (approx 10us)
//	/*
//	 * Some peripherals don't need a start condition, like UART, So as soon as you enable the DMA, the transfer will begin
//		While Peripherals like ADC needs the Start condition, so Start the ADC later in the program, to enable the transfer */
//}


void ADC_IRQHandler()
{
	// Check if Overrun occurred on ADC1
	if (ADC1->SR & ADC_SR_OVR) {
		 GPIOG->ODR^=GPIO_ODR_OD6;

		// Disable and Re-Enable the ADC to prevent Data Corruption
		ADC1->CR2 &= ~(1<<0);   // ADON =0 Disable ADC1
		ADC1->CR2 |= 1<<0;   // ADON =1 enable ADC1

		/* To start the DMA again, we need to update the NDTR Counter and also the Interrupt Flags must be cleared
	    NDTR can only be Updated while the DMA is Disabled
	    */
		DMA2_Stream0->CR &= ~(1<<0); // Disable the DMA2
		DMA2->LIFCR = 0xffffffff; 	// Clear the Interrupt pending flags. This is important before restarting the DMA
		DMA2->HIFCR = 0xffffffff;
		DMA2_Stream0->NDTR = 2; // Set the data size in NDTR Register
		DMA2_Stream0->CR |= 1<<0; // Enable the DMA2
		ADC1->CR2 |= (1<<30);  // start the ADC again
		ADC1->SR &= ~ADC_SR_OVR; 	// Clear the flag by writing 0 to it
	}
}


