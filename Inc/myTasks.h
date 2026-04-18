

// Filled in Task_GetStmSensorsValue()
typedef struct {
    int tempInteger;
    int tempDecimal;
    int VddInteger;
    int VddDecimal;
    int VbatInteger;
    int VbatDecimal;
} StmSensorData_t;


extern uint16_t adc_buff[2];
extern uint16_t VrefCal;

void Task_Init(void *pvParameters);

