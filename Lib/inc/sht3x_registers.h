#pragma once
#include <cstdint>
#include <array>

namespace sht3x {
    constexpr uint8_t SHT3X_ADDR = 0x44;

    enum class SSHT3xRegister : uint16_t {
        // Polling mode measurement
        GETDATA_POLLING_H             = 0x2400, ///< measurement: polling, high repeatability
        GETDATA_POLLING_M             = 0x240B, ///< measurement: polling, medium repeatability
        GETDATA_POLLING_L             = 0x2416, ///< measurement: polling, low repeatability

        READ_SERIAL_NUMBER            = 0x3780, ///< Read the chip serial number

        // Clock stretching enabled measurement
        GETDATA_H_CLOCKENBLED         = 0x2C06, ///< Measurement: high repeatability
        GETDATA_M_CLOCKENBLED         = 0x2C0D, ///< Measurement: medium repeatability
        GETDATA_L_CLOCKENBLED         = 0x2C10, ///< Measurement: low repeatability

        // Periodic mode: 0.5 mps
        SETMODE_H_FREQUENCY_HALF_HZ   = 0x2032, ///< Periodic 0.5 mps, high repeatability
        SETMODE_M_FREQUENCY_HALF_HZ   = 0x2024, ///< Periodic 0.5 mps, medium repeatability
        SETMODE_L_FREQUENCY_HALF_HZ   = 0x202F, ///< Periodic 0.5 mps, low repeatability

        // Periodic mode: 1 mps
        SETMODE_H_FREQUENCY_1_HZ      = 0x2130, ///< Periodic 1 mps, high repeatability
        SETMODE_M_FREQUENCY_1_HZ      = 0x2126, ///< Periodic 1 mps, medium repeatability
        SETMODE_L_FREQUENCY_1_HZ      = 0x212D, ///< Periodic 1 mps, low repeatability

        // Periodic mode: 2 mps
        SETMODE_H_FREQUENCY_2_HZ      = 0x2236, ///< Periodic 2 mps, high repeatability
        SETMODE_M_FREQUENCY_2_HZ      = 0x2220, ///< Periodic 2 mps, medium repeatability
        SETMODE_L_FREQUENCY_2_HZ      = 0x222B, ///< Periodic 2 mps, low repeatability

        // Periodic mode: 4 mps
        SETMODE_H_FREQUENCY_4_HZ      = 0x2334, ///< Periodic 4 mps, high repeatability
        SETMODE_M_FREQUENCY_4_HZ      = 0x2322, ///< Periodic 4 mps, medium repeatability
        SETMODE_L_FREQUENCY_4_HZ      = 0x2329, ///< Periodic 4 mps, low repeatability

        // Periodic mode: 10 mps
        SETMODE_H_FREQUENCY_10_HZ     = 0x2737, ///< Periodic 10 mps, high repeatability
        SETMODE_M_FREQUENCY_10_HZ     = 0x2721, ///< Periodic 10 mps, medium repeatability
        SETMODE_L_FREQUENCY_10_HZ     = 0x272A, ///< Periodic 10 mps, low repeatability

        GETDATA                       = 0xE000, ///< Readout measurements for periodic mode

        // Control commands
        STOP_PERIODIC_ACQUISITION_MODE = 0x3093, ///< Stop periodic acquisition mode
        SOFT_RESET                    = 0x30A2, ///< Soft reset
        HEATER_ENABLE                 = 0x306D, ///< Enable heater
        HEATER_DISABLE                = 0x3066, ///< Disable heater
        READ_STATUS_REG               = 0xF32D, ///< Read status register
        CLEAR_STATUS_REG              = 0x3041, ///< Clear status register

        // Alert limits: read
        READ_HIGH_ALERT_LIMIT_SET     = 0xE11F, ///< Read alert limits, high set
        READ_HIGH_ALERT_LIMIT_CLEAR   = 0xE114, ///< Read alert limits, high clear
        READ_LOW_ALERT_LIMIT_CLEAR    = 0xE109, ///< Read alert limits, low clear
        READ_LOW_ALERT_LIMIT_SET      = 0xE102, ///< Read alert limits, low set

        // Alert limits: write
        WRITE_HIGH_ALERT_LIMIT_SET    = 0x611D, ///< Write alert limits, high set
        WRITE_HIGH_ALERT_LIMIT_CLEAR  = 0x6116, ///< Write alert limits, high clear
        WRITE_LOW_ALERT_LIMIT_CLEAR   = 0x610B, ///< Write alert limits, low clear
        WRITE_LOW_ALERT_LIMIT_SET     = 0x6100  ///< Write alert limits, low set
    };

    constexpr uint16_t toRaw(SSHT3xRegister reg) {
        return static_cast<uint16_t>(reg);
    }
    constexpr uint8_t cmdMSB(SSHT3xRegister reg) {
        return static_cast<uint8_t>(toRaw(reg) >> 8);
    }
    constexpr uint8_t cmdLSB(SSHT3xRegister reg) {
        return static_cast<uint8_t>(toRaw(reg));
    }
    constexpr std::array<uint8_t,2> toBytes(SSHT3xRegister reg) {
        return { cmdMSB(reg), cmdLSB(reg) };
    }

    // NOTE: Bit-field allocation order is implementation-defined. This layout assumes
    // the first field maps to bit 0 (true for GCC on little-endian ARM). On other
    // compilers/targets, use explicit shifts and masks on the raw uint16_t instead.
#pragma pack(push, 1)
    struct sStatusRegister {
        uint16_t writeDataChecksumStatus  : 1;
        uint16_t cmdStatus : 1;
        uint16_t reserved0 : 2;
        uint16_t systemResetDetected : 1;
        uint16_t reserved1 : 5;
        uint16_t temperatureAlert : 1;
        uint16_t humidityAlert : 1;
        uint16_t reserved2 : 1;
        uint16_t heaterStatus : 1;
        uint16_t reserved3 : 1;
        uint16_t alertPendingStatus : 1;
    };
#pragma pack(pop)



}