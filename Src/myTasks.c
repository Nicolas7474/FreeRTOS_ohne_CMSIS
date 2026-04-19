/*******************************************************************************************
*  FreeRTOS Project - no CMSIS	/ MXCube / HAL  *  FreeRTOS Kernel V11.1.0  *  Avril 2026
*  Tasks - goal is to test FreeRTOS instructions
*******************************************************************************************/

#include "main.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "I2C.h"
#include "uart3.h"
#include "SPI1.h"
#include "HTU21D.h"
#include "MPU6050.h"

/**** LVGL  ****/
// Defines
#define RESOLUTION_HORIZONTAL 320
#define RESOLUTION_VERTICAL 480
#define SPI1_TIMEOUT 0x1000U
// LVLG PV
lv_display_t *lcd_disp;
volatile int lcd_bus_busy = 0;
// Sensors
float temper = 0, humidity = 0;
uint16_t val[2], valAVG[2], oldval[2];
float Temperature, V_Sense, V_Ref, Vbat, Vdd; // ADC variables
uint8_t cntAVG = 0; // poti
uint16_t val[2], valAVG[2], avg1 = 0, avg2 = 0; ; // PV for pots 10K
uint16_t VrefCal;
uint16_t adc_buff[2];
// encoder
int16_t oldclick = 0;
int direction, counter = 1;

//uint32_t duree_ns;
//uint32_t start = DWT->CYCCNT; // Start Measurement; uint32_t stop = DWT->CYCCNT; duree_ns = ((stop - start) * 1000) / 180;

QueueHandle_t xStmSensorsQueue; // Global handle for the queue
TickType_t xSSD1306ReservedUntil = 0; // Track when the Oled is free
SemaphoreHandle_t xI2CMutex = NULL;
SemaphoreHandle_t xUartMutex = NULL;
SemaphoreHandle_t xLVGLMutex;

UBaseType_t uxHighWaterMark;

// Declare tasks handles (must be global)
TaskHandle_t xTask_GetSensorsValueSTM = NULL, xDispStmSensorVal = NULL, xTask_DispPotADC = NULL,
			 xTask_HTU21D = NULL, xTask_MPU6050 = NULL, xTask_UartForMPU6050 = NULL, xTaskEncoder = NULL;

/* STATIC DECLARATIONS */
static void Task_OledScheduler(void *pvParameters);
static void Task_GetStmSensorsValue(void *pvParameters);
static void Task_DispStmSensorVal(void *pvParameters);
static void Task_DispPotADC(void *pvParameters);
static void Task_HTU21D(void *pvParameters);
static void Task_MPU6050(void *pvParameters);
static void Task_UartForMPU6050(void *pvParameters);
static void Task_Encoder(void *pvParameters);
static void Task_LVLG_Init(void *pvParameters);
// LVGL
static void lcd_send_cmd(lv_display_t *disp, const uint8_t *cmd, size_t cmd_size, const uint8_t *param, size_t param_size);
static void lcd_send_color(lv_display_t *disp, const uint8_t *cmd, size_t cmd_size, uint8_t *param, size_t param_size);


/*================ FREERTOS TASKS ====================*/

void Task_Init(void *pvParameters) {

	// Initialization
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	// Create tasks and tasks handles
	BaseType_t xTaskCreatedOk;

	xTaskCreatedOk = xTaskCreate(Task_OledScheduler, "T0", 128, NULL, 1, NULL);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_GetStmSensorsValue, "T1", 128, NULL, 1, &xTask_GetSensorsValueSTM);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_DispStmSensorVal, "T2", 128, NULL, 1, &xDispStmSensorVal);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_DispPotADC, "T3", 128, NULL, 2, &xTask_DispPotADC);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_HTU21D, "T4", 128, NULL, 1, &xTask_HTU21D);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_MPU6050, "T4", 128, NULL, 1, &xTask_MPU6050);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_UartForMPU6050, "T4", 128, NULL, 1, &xTask_UartForMPU6050);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_Encoder, "T5", 128, NULL, 1, &xTaskEncoder);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created
	xTaskCreatedOk = xTaskCreate(Task_LVLG_Init, "T6", 2048, NULL, 1, NULL);
	while(xTaskCreatedOk != pdPASS); // Failure, task not created

	// Create a queue to hold 1 structure
	xStmSensorsQueue = xQueueCreate(1, sizeof(StmSensorData_t));
	if (xStmSensorsQueue == NULL) {   /* Handle error: Not enough heap memory*/	}

	xI2CMutex = xSemaphoreCreateMutex(); // Create Mutex for I2C "atomic" operation
	xUartMutex = xSemaphoreCreateMutex(); // Create Mutex for I2C "atomic" operation
	xLVGLMutex = xSemaphoreCreateMutex();

	// The VREFINT_CAL value stored in VREFINT_CAL_ADDR is a 12-bit precision value stored in a 16-bit (8-bit x 2) location.
	VrefCal = *(volatile uint16_t *)0x1FFF7A2A; // VREFIN_CAL Raw data acquired at temp. of 30°C VDDA = 3.3V 0x1FFF 7A2A - 0x1FFF 7A2B

	// hardware initializations (NBdelay_ms is now active)
	ssd1306_Init(); // Init Oled I2C display
	HTU21D_Init(); // Init sensors
	MPU6050_Init (); // + Delay included in function -  Buffer time (tBUFF) between different slaves addresses

	// startup brief blank display
	if (xSemaphoreTake(xI2CMutex, 500) == pdPASS) {
		ssd1306_SetContrast(0x0C);
		ssd1306_Fill(White);
		ssd1306_UpdateScreen(); // execution time measured ≈32ms
		NBdelay_ms(500);
		ssd1306_Fill(Black);
		ssd1306_UpdateScreen();
		xSemaphoreGive(xI2CMutex);
	}

	vTaskDelete(NULL);	// Delete this task (it only runs once)
}

static void Task_OledScheduler(void *pvParameters) {
	// Alternate the screen update between the two tasks

	while (1)
	{
		xTaskNotifyGive(xTask_HTU21D);
		vTaskDelay(pdMS_TO_TICKS(3000));

		xTaskNotifyGive(xDispStmSensorVal);
		vTaskDelay(pdMS_TO_TICKS(3000));
	}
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
		vTaskDelay(pdMS_TO_TICKS(2000));
	}

}

static void Task_DispStmSensorVal(void *pvParameters) {

	while (1)
	{
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // The block below will only run after a notification is received

		StmSensorData_t data;
		// Block indefinitely (portMAX_DELAY) until a message arrives and if the poti-delay has expired
		if ((xQueueReceive(xStmSensorsQueue, &data, 2000) == pdPASS) && (xTaskGetTickCount() > xSSD1306ReservedUntil)) {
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
				while(GetState_I2C(&hi2c1) != I2C_STATE_READY) { vTaskDelay(1); } // wait I2C bus is free
				ssd1306_UpdateScreen();
				xSemaphoreGive(xI2CMutex);
			}
			if (xSemaphoreTake(xLVGLMutex, pdMS_TO_TICKS(50)) == pdPASS) {
				lv_label_set_text_fmt(objects.lab_tmp, "%d.%02d", data.tempInteger, data.tempDecimal);
				lv_label_set_text_fmt(objects.lab_vdd, "%d.%03d", data.VddInteger,  data.VddDecimal);
				lv_label_set_text_fmt(objects.lab_vbat, "%d.%03d", data.VbatInteger, data.VbatDecimal);
				xSemaphoreGive(xLVGLMutex);
			}
		}
	}
}

static void Task_HTU21D(void *pvParameters) {

	while (1)
	{
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // The block below will only run after a notification is received

		if(xTaskGetTickCount() > xSSD1306ReservedUntil) {
			Delay_us_TIM7(10); // Buffer time (tBUFF) between different slaves addresses - here bare minimum is 8µs
			uint8_t Rxbuffer[3];
			char floatArr1[20], floatArr2[20], floatArr3[20];

			// Protect the I2C bus: only one task at once allowed to run it with high priority
			if (xSemaphoreTake(xI2CMutex, 2000) == pdPASS) {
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

						ssd1306_Fill(Black);
						ssd1306_SetCursor(2, 0);
						ssd1306_WriteString(floatArr1, Font__11x18, White);
						ssd1306_SetCursor(2, 24);
						ssd1306_WriteString(floatArr2, Font__7x10, White);
						ssd1306_SetCursor(2, 40 );
						ssd1306_WriteString(floatArr3, Font__7x10, White);
						ssd1306_UpdateScreen();
					}
				}
			}
			xSemaphoreGive(xI2CMutex);
		}
	}
}

static void Task_MPU6050(void *pvParameters) {
	vTaskDelay(pdMS_TO_TICKS(2500));
	while (1)
	{
		//char floatArr[35];
		//float tempe = MPU6050_Read_Temp();
		MPU6050_Gyro_t GyroData;
		if (xSemaphoreTake(xI2CMutex, 1000) == pdPASS) {
			GyroData = MPU6050_Read_Gyro();
			xSemaphoreGive(xI2CMutex);
		}
		//bare_snprintf(floatArr, 34, "T: %.1f Gx: %.1f Gy: %.1f Gz: %.1f \n ", tempe, GyroData.Gx, GyroData.Gy, GyroData.Gz ); // float rounded to 1 decimal
		//UART_Send_IT((uint8_t*)floatArr, 34);
		uint32_t bitsToSend = 0;
		if(GyroData.Gx < -30.0)	bitsToSend = 1;
		if(GyroData.Gy < -30.0)	bitsToSend |= 2;
		if(bitsToSend != 0)
			 // eSetValueWithOverwrite is often preferred when the most recent state is the only thing that matters
			xTaskNotify(xTask_UartForMPU6050, bitsToSend, eSetValueWithOverwrite);
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
	vTaskDelay(pdMS_TO_TICKS(100));
}
static void Task_UartForMPU6050(void *pvParameters) {
	while (1)
	{
		uint32_t notifiedValue;

		if (xTaskNotifyWait(
				0x00,               // Bits to clear on entry (usually = none)
				0xFFFFFFFF,         // Bits to clear on exit (clear everything)
				&notifiedValue,     // Variable to store the bits
				portMAX_DELAY       // Wait forever
		) == pdPASS) {

			/* Check which bits were received */
			if (xSemaphoreTake(xUartMutex, pdMS_TO_TICKS(100)) == pdPASS) {
				if (notifiedValue & 3)
					UART_Send_IT((uint8_t*)"Gx & Gy too low", 16);
				else if (notifiedValue & 1)
					UART_Send_IT((uint8_t*)"Gx too low", 12);
				else if (notifiedValue & 2)
					UART_Send_IT((uint8_t*)"Gy too low", 12);
				xSemaphoreGive(xUartMutex);
			}
			// No delay needed here
		}
	}
}


static void Task_DispPotADC(void *pvParameters) {
	vTaskDelay(pdMS_TO_TICKS(1000));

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
				if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(200)) == pdPASS) {
					// Execution time of this block: ≈10ms (I2C = 400Khz)
					ssd1306_Fill(Black);
					ssd1306_SetCursor(0, 5);
					ssd1306_WriteString(arr1, Font__16x26, White); // write first value
					ssd1306_SetCursor(60, 35);
					ssd1306_WriteString(arr2, Font__16x26, White); // write second value
					ssd1306_UpdateScreen();
					xSemaphoreGive(xI2CMutex);
					if (xSemaphoreTake(xUartMutex, pdMS_TO_TICKS(100)) == pdPASS) {
						UART_Send_IT((uint8_t*)arr1, 3); // takes 2,4µs (with callback included: 271µs)
						xSemaphoreGive(xUartMutex);
					}
					xSSD1306ReservedUntil = xTaskGetTickCount() + pdMS_TO_TICKS(1000); // Set delay timer for 500ms
				}
			}
			oldval[0] = valAVG[0];
			oldval[1] = valAVG[1];
		}
		vTaskDelay(pdMS_TO_TICKS(7)); // good compromise for reactivity
	}
}

void Task_Encoder(void *pvParameters) {
	const uint16_t brightness[] = {30, 100, 200, 340, 500, 900};

	for( ;; ) {

		//  Wait here indefinitely until the ISR "Gives" a notification.
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Puts the task into a Blocked state (consuming 0% CPU) until the ISR triggers

		if(TIM8->CNT - oldclick > 2 || TIM8->CNT - oldclick < -2) {
			direction = (TIM8->CR1 & TIM_CR1_DIR) >> TIM_CR1_DIR_Pos; // 0: Counter used as upcounter, 1: downcounter
			counter = direction == 0 ? counter + 1 : counter - 1;
			//			bare_snprintf(l_counter, 2, "%d", counter);
			//			lv_label_set_text(objects.lab_bright, l_counter);
			if(counter >= 5) counter = 5;
			else if(counter < 0) counter = 0;
			// Update PWM (TIM5)
			TIM5->CCR2 = brightness[counter];
			oldclick = TIM8->CNT; // not ct because we trigger from +3 difference and it will be always behind

			vTaskDelay(pdMS_TO_TICKS(20)); // Debounce delay: sleep for 20ms
			ulTaskNotifyTake(pdTRUE, 0); // clear the ISR notifications that might have arrived during the debounce so the function won't start again immediately
		}
	}
}


static void Task_LVLG_Init(void *pvParameters) {

	lv_init(); // Initialise LVGL UI library // no need #include "./src/drivers/display/st7796/lv_st7796.h"
	// Tell LVGL to use the FreeRTOS tick count as its heartbeat
	lv_tick_set_cb((lv_tick_get_cb_t)xTaskGetTickCount); // LVLG version > 9.0 no need to call lv_tick_inc(1) every ms

	/* Create the default LVGL display object and the LCD display driver */
	lcd_disp = lv_st7796_create(RESOLUTION_HORIZONTAL, RESOLUTION_VERTICAL, LV_LCD_FLAG_NONE, lcd_send_cmd, lcd_send_color);
	lv_display_set_color_format(lcd_disp, LV_COLOR_FORMAT_RGB565_SWAPPED);
	lv_display_set_rotation(lcd_disp, LV_DISPLAY_ROTATION_270); // see line 180 in lv_lcd_generic_mipi.c

	/* Allocate draw buffers on the heap. In this example we use two partial buffers of 1/10th size of the screen */
	lv_color_t * buf1 = NULL;
	lv_color_t * buf2 = NULL;

	// uint32_t buf_size = RESOLUTION_HORIZONTAL * RESOLUTION_VERTICAL / 10 * 2; // for single buffer (2 bytes per pixel - RGB565)
	uint32_t buf_size = RESOLUTION_HORIZONTAL * RESOLUTION_VERTICAL / 10; // for double buffer

	buf1 = lv_malloc(buf_size);
	if(buf1 == NULL) {
		LV_LOG_ERROR("display draw buffer malloc failed");
		return;
	}
	buf2 = lv_malloc(buf_size);
	if(buf2 == NULL) {
		LV_LOG_ERROR("display buffer malloc failed");
		lv_free(buf1);
		return;
	}
	lv_display_set_buffers(lcd_disp, buf1, buf2, buf_size, LV_DISPLAY_RENDER_MODE_PARTIAL);  /*Set an initialized buffer*/
	ui_init(); // start the EEZ graphics

	// Instead of vTaskDelete(NULL), use an infinite loop:
	while(1) {
		// Mutex protects LVGL internal state - mandatory when passing LVGL objects (avoid freeze)
		if (xSemaphoreTake(xLVGLMutex, pdMS_TO_TICKS(50)) == pdPASS) {
			lv_timer_handler();
			xSemaphoreGive(xLVGLMutex);
		}
		uxHighWaterMark = uxTaskGetStackHighWaterMark(NULL);
		// This replaces your 30ms timer period
		vTaskDelay(pdMS_TO_TICKS(30));
	}

}

/* Platform-specific implementation of the LCD send command function. In general this should use polling transfer. */
/* LVLG: Send short command to the ST7796 LCD. This function shall wait until the transaction finishes ( = polling) */
static void lcd_send_cmd(lv_display_t *disp, const uint8_t *cmd, size_t cmd_size, const uint8_t *param, size_t param_size)
{
	while (lcd_bus_busy);   /* wait until previous transfer is finished */
	csLOW2(); // CHIP_SELECT LOW
	csLOW1(); // SEND_CMD
	if(SPI1_Transmit((uint8_t *)cmd, cmd_size, 100) == Bare_OK) {
		csHIGH1(); // DC high, Send data
		/* for short data blocks we use polling transfer */
		SPI1_Transmit((uint8_t *)param, (uint16_t)param_size, 100);
		csHIGH2(); //CHIP_DESELECT;
	}
}

/* LVLG: Send large array of pixel data to the ST7796 LCD. If necessary, this function has to do the byte-swapping.
 * This function can do the transfer in the background. */
static void lcd_send_color(lv_display_t *disp, const uint8_t *cmd, size_t cmd_size, uint8_t *param, size_t param_size)
{
	while (lcd_bus_busy);   /* wait until previous transfer is finished */
	csLOW2(); // CHIP_SELECT LOW
	csLOW1(); // SEND_CMD
	/* send command */
	if(SPI1_Transmit((uint8_t *)cmd, cmd_size, 10) == Bare_OK) {
		// while(GetState_SPI1() != SPI_READY);  // already included in the Tx function
		/* DCX high (data) */
		csHIGH1(); // DC high, Send data
		/* for color data use DMA transfer */
		lcd_bus_busy = 1;
		SPI1_Transmit_DMA(param, (uint16_t)param_size); 	// HAL_SPI_Transmit_DMA(&hspi1, param, (uint16_t)param_size / 2);
	}
	// End of transfer (here - no callback)
	while(GetState_SPI1() != SPI_READY); // redondant..
	csHIGH2(); //CHIP_DESELECT;
	lcd_bus_busy = 0;
	lv_display_flush_ready(disp);
}

// ISR of TIM8 Update (Rotary encoder)
void TIM8_CC_IRQHandler(void) {
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if(TIM8->SR & TIM_SR_CC1IF) {
		TIM8->SR &= ~TIM_SR_CC1IF; // clear CC1IF: Capture/Compare 1 & 2 interrupt flags
		if(xTaskEncoder != NULL)
			/* vTaskNotifyGiveFromISR() will set *pxHigherPriorityTaskWoken to pdTRUE if sending the notification caused a task to unblock,
				and the unblocked task has a priority higher than the currently running task. */
			vTaskNotifyGiveFromISR(xTaskEncoder, &xHigherPriorityTaskWoken); 	// Unblock the task immediately
	}
	if(TIM8->SR & TIM_SR_CC2IF)
		TIM8->SR &= ~TIM_SR_CC2IF;

	/* 	Force a context switch if the encoder task is higher priority than current task.
	 ("If vTaskNotifyGiveFromISR()sets xHigherPriorityTaskWoken value to pdTRUE then a context switch should be requested before the interrupt is exited.")
	 It avoids the scheduler jumping back to the last function and wait it is ready (most of the time is) to change on the next ms to xTaskEncoder() */
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
