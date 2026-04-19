/****************************************************/
/*		FreeRTOS Project - no CMSIS	- no HAL    	*/
/*		FreeRTOS Kernel V11.1.0	- Avril 2026		*/
/****************************************************/


#include "stm32f469xx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "myTimers.h"
#include "myConfig.h"
#include "myFirst_adc.h"
#include "myTasks.h"

#include "lvgl.h"
#include "ui.h" // EEZ
#include "vars.h" // variables from EEZ

// FreeRTOS includes
#include "FreeRTOS.h"   // Must come first; Contains the kernel configuration.
#include "task.h"       // Required for xTaskCreate, vTaskStartScheduler, and vTaskDelay.
#include "queue.h"		// Queues or Semaphores/Mutexes are used
#include "semphr.h"		// Specifically for Semaphores and Mutexes (it actually relies on queue.h).
#include "timers.h"		// If configUSE_TIMERS is set to 1
#include "event_groups.h"		// set configUSE_EVENT_GROUPS to 1 is set
//#include "stream_buffer.h"	// Stream or Message buffers are used

// communication bus includes
#include "BareM_Def.h"

int bare_snprintf(char* buf, size_t size, const char* format, ...); // faster equivalent of snprintf()







