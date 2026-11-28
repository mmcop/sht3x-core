#include "app_main.h"

#include <atomic>
#include <cstdio>
#include "sht3x.h"

namespace {
    struct I2cPort {
        I2C_HandleTypeDef* hi2c;
        uint32_t timeoutMs;
    };

    bool halI2cWrite(void* ctx, uint8_t addr, const uint8_t* data, size_t len) {
        auto* port = static_cast<I2cPort*>(ctx);
        return HAL_I2C_Master_Transmit(port->hi2c, addr << 1,
            const_cast<uint8_t*>(data), static_cast<uint16_t>(len), port->timeoutMs ) == HAL_OK;
    }
    bool halI2cRead(void* ctx, uint8_t addr, uint8_t* data, size_t len) {
        auto* port = static_cast<I2cPort*>(ctx);
        return HAL_I2C_Master_Receive(port->hi2c, addr << 1,
            data, static_cast<uint16_t>(len), port->timeoutMs ) == HAL_OK;
    }

    void delay(uint32_t ms) {
        HAL_Delay(ms);
    }
}

namespace {
    TIM_HandleTypeDef* s_statusTim = nullptr;
    UART_HandleTypeDef* s_consoleUart = nullptr;
    sht3x::Bus s_sensorBus = {};
    I2cPort s_sensorPort = {};

    std::atomic<bool> s_faultBlink {false};
    std::atomic<bool> s_measurementDue {false};
}

void app_main(AppPeripherals peripherals) {
    s_statusTim = peripherals.statusTim;
    s_consoleUart = peripherals.consoleUart;

    if (s_statusTim != nullptr) {
        __HAL_TIM_SET_COMPARE(s_statusTim, TIM_CHANNEL_1, 5000);
        HAL_TIM_PWM_Start(s_statusTim, TIM_CHANNEL_1);
        __HAL_TIM_CLEAR_FLAG(s_statusTim, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(s_statusTim);
    }

    bool sensorReady = false;
    if (peripherals.sensorI2c != nullptr) {
        s_sensorPort = {peripherals.sensorI2c, 50};
        s_sensorBus = {halI2cWrite, halI2cRead, delay, &s_sensorPort};
        if (sht3x::begin(s_sensorBus, sht3x::SHT3X_ADDR) == sht3x::Status::Ok &&
            sht3x::startPeriodicMeasurement(s_sensorBus, sht3x::SHT3X_ADDR, sht3x::MeasureFrequency::Hz4, sht3x::Repeatability::High) == sht3x::Status::Ok) {
            sensorReady = true;
        }else s_faultBlink.store(true);
    }else s_faultBlink.store(true);

    s_measurementDue.store(false);
    while (1) {
        if (s_measurementDue.exchange(false) && s_sensorBus.isValid() && sensorReady) {
            sht3x::Measurements measurements = {};
            if (sht3x::fetchPeriodicMeasurement(s_sensorBus, sht3x::SHT3X_ADDR, measurements) != sht3x::Status::Ok) s_faultBlink.store(true);
            printf("Temperature: %.2f C , Humidity: %.2f\r\n", measurements.temperature, measurements.humidity);
        }
    }
}

extern "C" {
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim == s_statusTim) {
        s_measurementDue.store(true);
        if (s_faultBlink.load()) {
            uint32_t ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_1);
            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, (ccr > 0) ? 0 : 5000);
        }
    }
}
int _write(int, char* ptr, int len) {
    if (s_consoleUart != nullptr) {
        HAL_UART_Transmit(s_consoleUart, reinterpret_cast<uint8_t*>(ptr), len, 100);
    }
    return len;
}
}