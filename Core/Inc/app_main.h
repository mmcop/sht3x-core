#pragma once
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C"{
#endif
typedef struct {
    I2C_HandleTypeDef*  sensorI2c;
    TIM_HandleTypeDef*  statusTim;
    UART_HandleTypeDef* consoleUart;
}AppPeripherals;

    void app_main(AppPeripherals peripherals);

#ifdef __cplusplus
}
#endif