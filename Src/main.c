/*******************************************************************************************/
/*  FreeRTOS Project - no CMSIS	/ MXCube / HAL  *  FreeRTOS Kernel V11.1.0  *  Avril 2026									*/
/*
 * Example with several components:
 * - Internal STM32 sensors values (temp, voltages) displayed on SSD306 (I2C1) and ST7796S (SPI1)
 * - HTU21D values and 10K potentiometer value (ADC) displayed on SSD1306
 * - MUP6050 values sent to uart (pot. value too)
 * - Rotary encoder to set the LCD brightness												*/
/********************************************************************************************/
// GPIOG->ODR^=GPIO_ODR_OD6; //toggle PG6 (green)
// turns off: GPIOG->BSRR = GPIO_BSRR_BS6;
// GPIOD->ODR^=GPIO_ODR_OD4; // orange
//GPIOD->BSRR = GPIO_BSRR_BS4; // turns off oarange

#include "main.h"
#include <math.h>
#include <stdarg.h>
#include "I2C.h"
#include "uart3.h"
#include "SPI1.h"


TimerHandle_t xMyHeartBeatTimer;

// Lookup table to avoid calling pow() or looping for float precision
static const float pow10_lookup[] = { 1.0f, 10.0f, 100.0f, 1000.0f, 10000.0f, 100000.0f, 1000000.0f };

static void vSetupTimerHeartBeat(void);
static void vMyHeartBeatTimerCallback(TimerHandle_t xTimer);

int main (void)
{
	// Initialization functions*/
	activateFPU(); // for sensors calculations
	SysClockConfig();
	GPIO_Config();
	InterruptGPIO_Config();
	TIM2_Init(); // Timer 1Hz for STM Vbat and TempSensor
	ITM_Init(); // SWV debug enable
	PWM_TIM5_Init(); // PWM backlight LCD
	TIM8_Init(); // TIM8 in Encoder Mode

	/* Turns off the leds at start up*/
	GPIOD->ODR^=GPIO_ODR_OD4; //orange
	GPIOD->ODR^=GPIO_ODR_OD5; // red
	GPIOG->ODR^=GPIO_ODR_OD6; // green

	/**** Enable the communication bus ****/
	BareM_StatusTypeDef Ic_s = I2C1_Init(&hi2c1, 400); // Enable I2C1 and set the speed in Khz of the bus
	BareM_StatusTypeDef Ut_s = Uart3_Init(&huart3, 115200);
	BareM_StatusTypeDef Sp_s = SPI1_Init();
	while(Ic_s != Bare_OK || Ut_s != Bare_OK || Sp_s != Bare_OK); // enable I2C bus

	I2C_Bus_Recovery(&hi2c1); // avoid the very first Byte (address) after startup without response (NACK)

	/**** ADC INIT FOR SENSORS AND POTS ****/
	ADC1_Base_Init(); // Init the ADC for stm sensors and the two pots
	ADC1_InternalSensors_Init();
	ADC1_Potentiometers_DMA_Init((uint32_t )&ADC1->DR, (uint32_t)adc_buff, 2); //  (uint32_t)adc_buff -> do it better

	/****	FREERTOS INIT	****/
	NVIC_SetPriorityGrouping(0); // gives all available bits to Pre-emption and no bits to Sub-priority (because a sub-priority cannot interrupt a running interrupt)
	BaseType_t xTaskCreatedOk = xTaskCreate(Task_Init, "Init", 256, NULL, 4, NULL); // Create the bootstrap task
	if(xTaskCreatedOk != pdPASS) return -1; // Failure, task not created
	// configure FreeRTOS timer
	vSetupTimerHeartBeat();
	// Start scheduler (never returns)
	vTaskStartScheduler();

	for(;;);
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
static void vMyHeartBeatTimerCallback(TimerHandle_t xTimer) {
    // This code runs when the timer expires - keep it short and fast!
	GPIOK->ODR ^= GPIO_ODR_OD3; // only to toggle PK3 (bleu)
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


int bare_snprintf(char* buf, size_t size, const char* format, ...) {
	// Homemade snprintf function, runs almost 2x faster as the original (in this code: 5,5µs vs 10,2µs)
    va_list args;
    va_start(args, format);

    char* ptr = buf;
    char* const end = buf + size - 1;

    while (*format && ptr < end) {
        if (*format == '%' && *(format + 1)) {
            format++;

            uint8_t width = 0;
            uint8_t precision = 6;

            // --- Parse Width (e.g., %05d) ---
            if (*format == '0') {
                format++;
                while (*format >= '0' && *format <= '9') {
                    width = width * 10 + (*format - '0');
                    format++;
                }
            }

            // --- Parse Precision (e.g., %.3f) ---
            if (*format == '.') {
                format++;
                precision = 0;
                while (*format >= '0' && *format <= '9') {
                    precision = precision * 10 + (*format - '0');
                    format++;
                }
                if (precision > 6) precision = 6;
            }

            // --- SIGNED INTEGER (%d) ---
            if (*format == 'd') {
                int32_t val = va_arg(args, int32_t);
                uint32_t uval = (val < 0) ? (uint32_t)-val : (uint32_t)val;
                if (val < 0 && ptr < end) *ptr++ = '-';

                char tmp[11];
                int i = 10;
                do {
                    uint32_t next_uval = (uint32_t)(((uint64_t)uval * 0xCCCCCCCD) >> 35);
                    tmp[i--] = (char)(uval - (next_uval * 10)) + '0';
                    uval = next_uval;
                } while (uval > 0);

                int count = 10 - i;
                while (width > count && ptr < end) { *ptr++ = '0'; width--; }
                for (int j = i + 1; j <= 10 && ptr < end; j++) *ptr++ = tmp[j];
            }
            // --- UNSIGNED INTEGER (%u) ---
            else if (*format == 'u') {
                uint32_t uval = va_arg(args, uint32_t);
                char tmp[11];
                int i = 10;
                do {
                    uint32_t next_uval = (uint32_t)(((uint64_t)uval * 0xCCCCCCCD) >> 35);
                    tmp[i--] = (char)(uval - (next_uval * 10)) + '0';
                    uval = next_uval;
                } while (uval > 0);

                int count = 10 - i;
                while (width > count && ptr < end) { *ptr++ = '0'; width--; }
                for (int j = i + 1; j <= 10 && ptr < end; j++) *ptr++ = tmp[j];
            }
            // --- HEXADECIMAL (%x) ---
            else if (*format == 'x') {
                uint32_t uval = va_arg(args, uint32_t);
                char tmp[8];
                int i = 7;
                do {
                    uint32_t digit = uval & 0xF;
                    tmp[i--] = (char)(digit < 10 ? digit + '0' : (digit - 10) + 'a');
                    uval >>= 4;
                } while (uval > 0);

                int count = 7 - i;
                while (width > count && ptr < end) { *ptr++ = '0'; width--; }
                for (int j = i + 1; j <= 7 && ptr < end; j++) *ptr++ = tmp[j];
            }
            // --- FLOAT (%f) ---
            else if (*format == 'f') {
                float val = (float)va_arg(args, double);
                if (val < 0 && ptr < end) { *ptr++ = '-'; val = -val; }

                uint32_t ipart = (uint32_t)val;
                float fpart = val - (float)ipart;

                char tmp[11];
                int i = 10;
                uint32_t temp_ipart = ipart;
                do {
                    uint32_t next_i = (uint32_t)(((uint64_t)temp_ipart * 0xCCCCCCCD) >> 35);
                    tmp[i--] = (char)(temp_ipart - (next_i * 10)) + '0';
                    temp_ipart = next_i;
                } while (temp_ipart > 0);

                int count = 10 - i;
                while (width > count && ptr < end) { *ptr++ = '0'; width--; }
                for (int j = i + 1; j <= 10 && ptr < end; j++) *ptr++ = tmp[j];

                if (precision > 0 && ptr < end) {
                    *ptr++ = '.';
                    uint32_t ifpart = (uint32_t)(fpart * pow10_lookup[precision] + 0.5f);
                    char ftmp[8];
                    for (int k = precision - 1; k >= 0; k--) {
                        uint32_t next_f = (uint32_t)(((uint64_t)ifpart * 0xCCCCCCCD) >> 35);
                        ftmp[k] = (char)(ifpart - (next_f * 10)) + '0';
                        ifpart = next_f;
                    }
                    for (int k = 0; k < precision && ptr < end; k++) *ptr++ = ftmp[k];
                }
            }
            // --- STRING (%s) ---
            else if (*format == 's') {
                char* s = va_arg(args, char*);
                while (*s && ptr < end) *ptr++ = *s++;
            }
        } else {
            *ptr++ = *format;
        }
        format++;
    }

    *ptr = '\0';
    va_end(args);
    return (int)(ptr - buf);
}
