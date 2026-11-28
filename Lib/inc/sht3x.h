#pragma once
#include "sht3x_registers.h"
#include <cstddef>


namespace sht3x {
    enum class Status {
        Ok, I2cError, CrcError, BufferOverFlow, CommandFailed, DeviceNotFound
    };

    enum class Repeatability { Low, Medium, High };
    enum class ClockStretch { Disabled, Enabled };
    enum class MeasureFrequency {
        Hz0_5,
        Hz1,
        Hz2,
        Hz4,
        Hz10,
    };

    struct Bus {
        bool (*write)(void* ctx, uint8_t addr, const uint8_t* data, size_t len);
        bool (*read)(void* ctx, uint8_t addr, uint8_t* data, size_t len);
        void (*delay)(uint32_t ms);
        void* ctx; //i2c handler

        bool isValid() const { return write && read && delay && ctx; }
    };

    struct Measurements {
        float temperature;
        float humidity;
    };

    Status begin(const Bus& bus, uint8_t addr);
    Status readSerialNumber(const Bus& bus, uint8_t addr, uint32_t& out);
    Status softReset(const Bus& bus, uint8_t addr);
    Status clearStatus(const Bus& bus, uint8_t addr);
    Status setHeater(const Bus& bus, uint8_t addr, bool enable);
    Status readStatusRegister(const Bus& bus, uint8_t addr, sStatusRegister& out);
    // ClockStretch::Enabled: no delay, the sensor holds SCL low until the result is ready.
    // The bus.read timeout must then be longer than the measurement time (16 ms for High).
    Status readTemperatureAndHumidity(const Bus& bus, uint8_t addr, Measurements& out,
                                      Repeatability r = Repeatability::High,
                                      ClockStretch cs = ClockStretch::Disabled);

    Status startPeriodicMeasurement(const Bus& bus, uint8_t addr, MeasureFrequency f,
                                    Repeatability r = Repeatability::High);
    Status fetchPeriodicMeasurement(const Bus& bus, uint8_t addr, Measurements& out);
    Status stopPeriodicMeasurement(const Bus& bus, uint8_t addr);
}