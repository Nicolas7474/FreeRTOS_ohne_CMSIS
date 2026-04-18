/*******************************************************************************************
*  FreeRTOS Project - no CMSIS	/ MXCube / HAL  *  FreeRTOS Kernel V11.1.0  *  Avril 2026
*  Tasks
*******************************************************************************************/

#include "main.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "I2C.h"
#include "HTU21D.h"
#include "uart3.h"

float temper = 0, humidity = 0;
uint16_t val[2], valAVG[2], oldval[2];
float Temperature, V_Sense, V_Ref, Vbat, Vdd; // ADC variables


uint8_t cntAVG = 0; // poti
uint16_t val[2], valAVG[2], avg1 = 0, avg2 = 0; ; // PV for pots 10K
uint16_t VrefCal;
uint16_t adc_buff[2];

uint32_t duree_ns;
//uint32_t start = DWT->CYCCNT; // Start Measurement; uint32_t stop = DWT->CYCCNT; duree_ns = ((stop - start) * 1000) / 180;

QueueHandle_t xStmSensorsQueue; // Global handle for the queue
TickType_t xSSD1306ReservedUntil = 0; // Track when the Oled is free
SemaphoreHandle_t xSSD1306Baton;
SemaphoreHandle_t xI2CMutex = NULL;

/* STATIC DECLARATIONS */
static void Task_GetStmSensorsValue(void *pvParameters);
static void Task_DispStmSensorVal(void *pvParameters);
static void Task_DispPotADC(void *pvParameters);
static void Task_HTU21D(void *pvParameters);

/*================ FREERTOS TASKS ====================*/

void Task_Init(void *pvParameters) {

	// Initialization
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	// Create tasks and tasks handles
	BaseType_t xTaskCreatedOk;
	TaskHandle_t xTask_GetSensorsValueSTM = NULL, xDispStmSensorVal = NULL, xTask_DispPotADC = NULL, xTask_HTU21D = NULL;

	xTaskCreatedOk = xTaskCreate(Task_GetStmSensorsValue, "T1", 128, NULL, 1, &xTask_GetSensorsValueSTM);
		while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_DispStmSensorVal, "T2", 128, NULL, 1, &xDispStmSensorVal);
		while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_DispPotADC, "T3", 512, NULL, 1, &xTask_DispPotADC);
		while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_HTU21D, "T4", 128, NULL, 1, &xTask_HTU21D);
		while(xTaskCreatedOk != pdPASS); // Failure, task not created

    // Create a queue to hold 1 structure
	xStmSensorsQueue = xQueueCreate(1, sizeof(StmSensorData_t));
	if (xStmSensorsQueue == NULL) {   /* Handle error: Not enough heap memory*/	}

	// Create binary semaphore and give it once so the first task can start
	xSSD1306Baton = xSemaphoreCreateBinary();
	xSemaphoreGive(xSSD1306Baton);
	xI2CMutex = xSemaphoreCreateMutex(); // Create Mutex for I2C "atomic" operation

	// The VREFINT_CAL value stored in VREFINT_CAL_ADDR is a 12-bit precision value stored in a 16-bit (8-bit x 2) location.
	VrefCal = *(volatile uint16_t *)0x1FFF7A2A; // VREFIN_CAL Raw data acquired at temp. of 30°C VDDA = 3.3V 0x1FFF 7A2A - 0x1FFF 7A2B

	// hardware initializations (NBdelay_ms is now active)
	ssd1306_Init(); // Init Oled I2C display
	HTU21D_Init(); // Init sensors
	// startup brief blank display
	ssd1306_SetContrast(0x0F);
	ssd1306_Fill(White);
	ssd1306_UpdateScreen(); // execution time measured ≈32ms
	NBdelay_ms(500);
	ssd1306_Fill(Black);
	ssd1306_UpdateScreen();

	vTaskDelete(NULL);	// Delete this task (it only runs once)
}

static void Task_GetStmSensorsValue(void *pvParameters) {
	// ADC internal sensors triggered by TIM2 every 2s - there is no dedicated DMA request for the injected group !
	while (1)
	{
		if(ADC1->SR & ADC_SR_JEOC) // flag end of conversion triggered every sec by TIM2 (no need to start conversion manually)
		{
			ADC1->SR &= ~ADC_SR_JEOC;  // Clear flag
			uint16_t rawTemp, rawVbat, VrawRefInt;
			StmSensorData_t data; // defined locally is safer and more thread-safe

			// Get the chip temperature
			rawTemp = ADC1->JDR1;    // Read result from Injected Data Register 1
			V_Sense = (float)(rawTemp * 3.3) / 4095.0; 	// Calculate The Temperature
			Temperature = ((V_Sense - 0.76) / 0.0025) + 25.0; // #define V_AT_25C  (1.43F); #define AVG_SLOPE (4.3F)
			// calculate +Vdd, including the factory-calibration data
			VrawRefInt = ADC1->JDR2;
			Vdd = 3.3*VrefCal/VrawRefInt; // for higher precision on ADC
			//  Prepare for Vbat (Next conversion)
			ADC->CCR &= ~ADC_CCR_TSVREFE; // Disable Temp Sensor
			ADC->CCR |= ADC_CCR_VBATE;    // Enable Vbat (Muxes CH18 to Vbat) for the next measurement
			Delay_us_TIM7(10); // stabilize channel value after switching Temp->Voltage
			// get the Battery voltage
			ADC1->CR2 |= ADC_CR2_JSWSTART; 	// manually start the injected group conversion TODO make the 3x measurements the same, without TIM2
			while(!(ADC1->SR & ADC_SR_JEOC));
			rawVbat = ADC1->JDR1; // Read result from Injected Data Register 1
			Vbat = ((float)rawVbat * 3.3 / 4095.0) * 4.0;
			// Prepare for Temperature (next cycle)
			ADC->CCR &= ~(1 << 22); 	// VBATE: VBAT disable (get temperature sensor -> ADC1_IN18 at the next passage)
			ADC->CCR |= ADC_CCR_TSVREFE;  // Enable Temp (Muxes CH18 to Temp Sensor

			// Adding values to the struct
			data.tempInteger = (int)Temperature;
			data.tempDecimal = (int)((Temperature - data.tempInteger) * 100); // Temp 2 decimal places
			if (data.tempDecimal < 0) data.tempDecimal = - data.tempDecimal;  // Handle negative values if necessary
			data.VddInteger = (int)Vdd;
			data.VddDecimal = (int)((Vdd - data.VddInteger) * 1000); // +Vdd, 3 decimal places
			data.VbatInteger = (int)Vbat;
			data.VbatDecimal = (int)((Vbat - data.VbatInteger) * 1000); // +Vbat, 3 decimal places

			xQueueOverwrite(xStmSensorsQueue, &data); // update with the latest value even if the queue is full (length is always 1 with xQueueOverwrite)
		}
		vTaskDelay(pdMS_TO_TICKS(1000));
	}

}

static void Task_DispStmSensorVal(void *pvParameters)
{
	while (1)
	{
		// Wait forever for the baton
		if(xSemaphoreTake(xSSD1306Baton, 100) == pdPASS) {
			StmSensorData_t data;
			// Block indefinitely (portMAX_DELAY) until a message arrives and if the poti-delay has expired
			if (xQueueReceive(xStmSensorsQueue, &data, 200) == pdPASS && xTaskGetTickCount() > xSSD1306ReservedUntil) {
				// Time for this 'if' block to execute ≈ 16ms (I2C = 400Khz)
				// The queue is normally always full (length = 1, updated every 1500ms)
				char floatArr1[14], floatArr2[14], floatArr3[14];
				// Fill first the buffers
				bare_snprintf(floatArr1, 13, "Temp:%d.%02dC", data.tempInteger, data.tempDecimal);
				bare_snprintf(floatArr2, 12, "+%d.%02d Vdd", data.VddInteger, data.VddDecimal);
				bare_snprintf(floatArr3, 12, "+%d.%02d Vbat", data.VbatInteger, data.VbatDecimal);
				// Protect the I2C bus: only one task at once allowed to run it (mutex, high priority)
				if (xSemaphoreTake(xI2CMutex, 500) == pdPASS) {
					ssd1306_Fill(Black);
					ssd1306_SetCursor(2, 0);
					ssd1306_WriteString(floatArr1, Font__11x18, White); // write Temp
					ssd1306_SetCursor(2, 25);
					ssd1306_WriteString(floatArr2, Font__11x18, White);  // write Vdd
					ssd1306_SetCursor(2, 46);
					ssd1306_WriteString(floatArr3, Font__11x18, White); // write Vbat
					while(GetState_I2C(&hi2c1) != I2C_STATE_READY); // wait I2C bus is free
					ssd1306_UpdateScreen();
					xSemaphoreGive(xI2CMutex);

				}
			}
			vTaskDelay(pdMS_TO_TICKS(2000));
			xSemaphoreGive(xSSD1306Baton); //Hand the baton to other Task
			vTaskDelay(pdMS_TO_TICKS(1)); // avoid the "Greedy Task" Phenomenon
		}
	}
}

static void Task_HTU21D(void *pvParameters)
{
	while (1)
	{
		if(xTaskGetTickCount() > xSSD1306ReservedUntil) {
			if((xSemaphoreTake(xSSD1306Baton, 500) == pdPASS)) {
				Delay_us_TIM7(10); // Buffer time (tBUFF) between different slaves addresses - here bare minimum is 8µs
				uint8_t Rxbuffer[3];
				char floatArr1[20], floatArr2[20], floatArr3[20];

				Ask_HTU21D_Temp(Rxbuffer); // 50ms measuring time (max) from sensor
				if(Get_HTU21_Status() == I2C_RX_TEMP_CMPLT) {
					bare_snprintf(floatArr1, 10, "HTU21D");

					if(Process_HTU21D_Temp(&temper, Rxbuffer) == HTU21_OK) {
						bare_snprintf(floatArr2, 18, "Temp.: %.2fC", temper); // float rounded to 1 decimal
					}
					Ask_HTU21D_Hygro(Rxbuffer);
				}
				if(Get_HTU21_Status() == I2C_RX_HYGRO_CMPLT) {
					if(Process_HTU21D_Hygro(&humidity, Rxbuffer) == HTU21_OK) {
						bare_snprintf(floatArr3, 16, "Hygro: %.2f%%", humidity);
						// Protect the I2C bus: only one task at once allowed to run it with high priority
						if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(200)) == pdPASS) {
							ssd1306_Fill(Black);
							ssd1306_SetCursor(2, 0);
							ssd1306_WriteString(floatArr1, Font__11x18, White);
							ssd1306_SetCursor(2, 24);
							ssd1306_WriteString(floatArr2, Font__7x10, White);
							ssd1306_SetCursor(2, 40 );
							ssd1306_WriteString(floatArr3, Font__7x10, White);
							ssd1306_UpdateScreen();
							xSemaphoreGive(xI2CMutex);
						}
					}
				}
				vTaskDelay(pdMS_TO_TICKS(3000));
				xSemaphoreGive(xSSD1306Baton);
				vTaskDelay(pdMS_TO_TICKS(1)); // Add a tiny delay here to let the scheduler switch to the other task before we try to "Take" it again
			}
		}
	}
}


static void Task_DispPotADC(void *pvParameters)
{
	vTaskDelay(pdMS_TO_TICKS(500));
	while (1)
	{
		/*   Since it's in continuous mode with DMA Circular mode, adc_buffer[0] (PB1) and adc_buffer[1] (PC2) update automatically
	 	 (if in polling mode: SWSTART +  while(!((ADC1->SR) & ADC_SR_EOC)); ADC1->SR = 0; wait for the EOC after starting) */
		uint16_t val[2], valAVG[2];

		val[0] = ((adc_buff[0] + 5) / 41); // sufficient once every 5ms
		val[1] = ((adc_buff[1] + 5) / 41);
		avg1 = avg1 + val[0]; // despite capacitor 1µF on potentiometer, values displayed still unstable
		avg2 = avg2 + val[1]; // doing a short averaging on the last 5 ADC values
		cntAVG++;

		// every 25ms look if the potentiometer was rotated (sufficient for smooth operation)
		if(cntAVG == 5) {

			valAVG[0] = avg1 / 5; // averaged over 3 values only
			valAVG[1] = avg2 / 5;
			avg1 = avg2 = cntAVG = 0;

			if((valAVG[0] < oldval[0]) || (valAVG[0] > oldval[0]) || (valAVG[1] < oldval[1]) || (valAVG[1] > oldval[1]))
			{
				char arr1[4], arr2[4];
				bare_snprintf(arr1, 4, "%d", (int)valAVG[0]);
				bare_snprintf(arr2, 4, "%d", (int)valAVG[1]);
				// Protect the I2C bus: only one task at once allowed to run it, and has high priority (mutex)
				if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(500)) == pdPASS) {
					// Execution time of this block: ≈10ms (I2C = 400Khz)
					ssd1306_Fill(Black);
					ssd1306_SetCursor(0, 5);
					ssd1306_WriteString(arr1, Font__16x26, White); // write first value
					ssd1306_SetCursor(60, 35);
					ssd1306_WriteString(arr2, Font__16x26, White); // write second value
					ssd1306_UpdateScreen();
					UART_Send_IT((uint8_t*)arr1, 3); // takes 2,4µs (with callback included: 271µs)
					xSemaphoreGive(xI2CMutex);
					xSSD1306ReservedUntil = xTaskGetTickCount() + pdMS_TO_TICKS(500); // Set delay timer for 500ms
				}
			}
			oldval[0] = valAVG[0];
			oldval[1] = valAVG[1];
		}
		vTaskDelay(pdMS_TO_TICKS(5));
	}
}
