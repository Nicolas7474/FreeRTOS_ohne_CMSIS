/********************************************************/
/*  FreeRTOS Project - no CMSIS	/ MXCube / HAL  		*/
/*	FreeRTOS Kernel V11.1.0	- Avril 2026				*/
/********************************************************/


// GPIOG->ODR^=GPIO_ODR_OD6; //toggle PG6 (green)
// turns off: GPIOG->BSRR = GPIO_BSRR_BS6;
// GPIOD->ODR^=GPIO_ODR_OD4; // orange
//GPIOD->BSRR = GPIO_BSRR_BS4; // turns off oarange
#include "stm32f469xx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "myTimers.h"
#include "myConfig.h"
#include "myFirst_adc.h"

#include "FreeRTOS.h"   // Must come first! Contains the kernel configuration.
#include "task.h"       // Required for xTaskCreate, vTaskStartScheduler, and vTaskDelay.
#include "queue.h"	// Queues or Semaphores/Mutexes are used
#include "semphr.h"	// Specifically for Semaphores and Mutexes (it actually relies on queue.h).
#include "timers.h"	// If configUSE_TIMERS is set to 1
#include "event_groups.h"	// set configUSE_EVENT_GROUPS to 1 is set
//#include "stream_buffer.h"	// Stream or Message buffers are used

#include "BareM_Def.h"
#include "I2C.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
//#include "ssd1306_tests.h" // to remove

TimerHandle_t xMyHeartBeatTimer;

UBaseType_t uxHighWaterMark;
uint8_t alt = 0; // alternate internal sensor of STM: +Vdd or +Vbat
float temper = 0, humidity = 0;
uint16_t adc_buff[2], val[2], valAVG[2], oldval[2];
float Temperature, V_Sense, V_Ref, Vbat, Vdd; // ADC variables
uint32_t rawValue, rawValue2, att, avg1 = 0, avg2 = 0;
uint16_t VrefCal, VrefInt = 0; // STM sensors

/* STATIC DECLARATIONS */
static void vSetupTimerHeartBeat(void);


int main (void)
{
	// Initialization functions*/
	activateFPU(); // for sensors calculations
	SysClockConfig();
	GPIO_Config();
	InterruptGPIO_Config();
	//USB_OTG_FS_Init();
	TIM2_Init(); // Timer 1Hz for STM Vbat and TempSensor
	ITM_Init(); // SWV debug enable


	/* Turns off the leds at start up*/
	GPIOD->ODR^=GPIO_ODR_OD4; //orange
	GPIOD->ODR^=GPIO_ODR_OD5; // red
	GPIOG->ODR^=GPIO_ODR_OD6; // green

	/* Enable communication bus */
	BareM_StatusTypeDef Ic_s = I2C1_Init(&hi2c1, 300); // set the speed in Khz of I2C bus
//	BareM_StatusTypeDef Ut_s = Uart3_Init(&huart3, 115200);
//	BareM_StatusTypeDef Sp_s = SPI1_Init();
	while(Ic_s != Bare_OK /*|| Ut_s != Bare_OK || Sp_s != Bare_OK*/); // enable I2C bus



	/******* INTERNAL SENSORS ***********/
	ADC_Init((uint32_t )&ADC1->DR, (uint32_t)adc_buff, 2); 	// configure ADC for sensors & potentiometers
	// The VREFINT_CAL value stored in VREFINT_CAL_ADDR is a 12-bit precision value stored in a 16-bit (8-bit x 2) location.
	VrefCal = *(volatile uint16_t *)0x1FFF7A2A; // VREFIN_CAL Raw data acquired at temp. of 30°C VDDA = 3.3V 0x1FFF 7A2A - 0x1FFF 7A2B
	ADC1->SR = 0;        // clear the status register
	ADC1->CR2 |= (1<<30); // SWSTART: Start conversion of regular channels

	BaseType_t statusTask_Sensors, statusTask2;
	(void)statusTask_Sensors; (void)statusTask2;

	NVIC_SetPriorityGrouping(0); // gives all available bits to Pre-emption and no bits to Sub-priority (because a sub-priority cannot interrupt a running interrupt)
	// Create tasks and tasks handles
	TaskHandle_t xTask_SensorsHandle = NULL, xTask2Handle = NULL;
	statusTask_Sensors = xTaskCreate(Task_Sensors, "T1", 192, NULL, 1, &xTask_SensorsHandle);
	statusTask2 = xTaskCreate(Task2, "T2", 128, NULL, 1, &xTask2Handle);

	vSetupTimerHeartBeat(); // configure FreeRTOS timer
	vTaskStartScheduler(); // Start scheduler (never returns)
}
/******	 End of main()	*********/


void Task_Init(void *pvParameters) {

    // hardware initializations (NBdelay_ms is now active)
	ssd1306_Init(); // Init Oled I2C display
	// startup display info
		ssd1306_SetContrast(0x0F);
		ssd1306_Fill(White);
		ssd1306_UpdateScreen();
		NBdelay_ms(2000);
		ssd1306_Fill(Black);


    // 2. Create your actual application tasks
//    xTaskCreate(Task_Telemetry, "Telemetry", 256, NULL, 2, NULL);
//    xTaskCreate(Task_Control,   "Control",   256, NULL, 3, NULL);

    // 3. Delete this task (it only runs once!)
    vTaskDelete(NULL);
}

void Task_Sensors(void *arg)
{
	// Function called every 2sec, TIM2 triggers the ADC that update the values every 1sec
	// ADC internal sensors triggered by TIM2 - there is no dedicated DMA request for the injected group !
	while (1)
	{
		//uxHighWaterMark = uxTaskGetStackHighWaterMark( NULL );
		if(ADC1->SR & ADC_SR_JEOC) // flag end of conversion triggered every sec by TIM2 (no need to start conversion manually)
		{
			ADC1->SR &= ~ADC_SR_JEOC;  // Clear flag
			GPIOD->ODR^=GPIO_ODR_OD4;
			if(!alt) { // Get the chip temperature and +Vdd

				rawValue2 = ADC1->JDR1;    // Read result from Injected Data Register 1
				V_Sense = (float)(rawValue2 * 3.3) / 4095.0; 	// Calculate The Temperature
				Temperature = ((V_Sense - 0.76) / 0.0025) + 25.0; // #define V_AT_25C  (1.43F); #define AVG_SLOPE (4.3F)
				// function below replace : snprintf which is too slow with floats (with integers is fine)
				int integer_part = (int)Temperature;
				int decimal_part = (int)((Temperature - integer_part) * 100); // 2 decimal places
				if (decimal_part < 0) decimal_part = -decimal_part;  // Handle negative values if necessary
				//lv_label_set_text_fmt(objects.lab_tmp, "%d.%02d", integer_part, decimal_part);
				VrefInt = ADC1->JDR2;
				// calculate the actual +Vdd voltage value, including the factory-calibration data
				Vdd = 3.3*VrefCal/VrefInt; // for higher precision on ADC
				integer_part = (int)Vdd;
				decimal_part = (int)((Vdd - integer_part) * 1000); // 2 decimal places
				if (decimal_part < 0) decimal_part = -decimal_part;  // Handle negative values if necessary
				//lv_label_set_text_fmt(objects.lab_vdd, "%d.%03d", integer_part, decimal_part);
				// --- PREPARE FOR Vbat (Next conversion) ---
				ADC->CCR &= ~ADC_CCR_TSVREFE; // Disable Temp Sensor
				ADC->CCR |= ADC_CCR_VBATE;    // Enable Vbat (Muxes CH18 to Vbat) for the next call
				alt = 1;
			}
			else {	// get the Battery voltage
				rawValue2 = ADC1->JDR1;    // Read result from Injected Data Register 1
				Vbat = ((float)rawValue2 * 3.3 / 4095.0) * 4.0;
				int integer_part = (int)Vbat;
				int decimal_part = (int)((Vbat - integer_part) * 1000); // 2 decimal places
				if (decimal_part < 0) decimal_part = -decimal_part;  // Handle negative values if necessary
				//lv_label_set_text_fmt(objects.lab_vbat, "%d.%03d", integer_part, decimal_part);
				// --- PREPARE FOR Temperature (Next cycle) ---
				ADC->CCR &= ~(1 << 22); 	// VBATE: VBAT disable (get temperature sensor -> ADC1_IN18 at the next passage)
				ADC->CCR |= ADC_CCR_TSVREFE;  // Enable Temp (Muxes CH18 to Temp Sensor
				alt = 0;
			}
		}
		vTaskDelay(pdMS_TO_TICKS(2000));
	}
}


void Task2(void *arg)
{
	while (1)
	{
		GPIOD->ODR^=GPIO_ODR_OD5; // red
		vTaskDelay(pdMS_TO_TICKS(500));
	}
}


void vMyHeartBeatTimerCallback(TimerHandle_t xTimer) {
    // This code runs when the timer expires - keep it short and fast!
	GPIOK->ODR ^= GPIO_ODR_OD3; //toggle PK3 (bleu)
}
static void vSetupTimerHeartBeat() {
    xMyHeartBeatTimer = xTimerCreate(
        "AutoTimer",            // Name for debugging
        pdMS_TO_TICKS(500),    // Period (e.g., 1000ms)
        pdTRUE,                 // pdTRUE for Auto-reload, pdFALSE for One-shot
        (void *) 0,             // Timer ID (useful if one callback handles multiple timers)
        vMyHeartBeatTimerCallback        // The callback function
    );

    if (xMyHeartBeatTimer != NULL) {
        // Timers don't start automatically; you must start them
        xTimerStart(xMyHeartBeatTimer, 0);
    }
}


void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
	// must provide this function if configCHECK_FOR_STACK_OVERFLOW is defined
	/* If you end up here, a task used more RAM than you gave it. */
	__asm("BKPT #0"); // Force a debugger break
	while(1);
}

//Optional debugging:
void vApplicationMallocFailedHook(void)
{
	while(1);
}
