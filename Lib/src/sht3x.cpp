#include "sht3x.h"

#include <cstring>

namespace sht3x {
namespace {
    constexpr size_t kMaxWords     = 2;
    constexpr size_t kDataBytes    = 2;               // MSB + LSB
    constexpr size_t kBytesPerWord = kDataBytes + 1;  // + CRC

    constexpr uint32_t kPowerUpMs   = 2;   // tPU max 1 ms (1.5 ms below 2.4 V)
    constexpr uint32_t kSoftResetMs = 2;   // tSR max 1.5 ms
    constexpr uint32_t kCmdGapMs    = 1;   // min. 1 ms between commands

    uint32_t measurementTimeMs(Repeatability r) {
        switch (r) {
            case Repeatability::Low:    return 5;
            case Repeatability::Medium: return 7;
            case Repeatability::High:
            default:                    return 16;   // tMEAS,h max 15 ms (15.5 ms below 2.4 V)
        }
    }

    SSHT3xRegister singleShotCommand(Repeatability r, ClockStretch cs) {
        if (cs == ClockStretch::Enabled) {
            switch (r) {
                case Repeatability::Low:    return SSHT3xRegister::GETDATA_L_CLOCKENBLED;
                case Repeatability::Medium: return SSHT3xRegister::GETDATA_M_CLOCKENBLED;
                case Repeatability::High:
                default:                    return SSHT3xRegister::GETDATA_H_CLOCKENBLED;
            }
        }
        switch (r) {
            case Repeatability::Low:    return SSHT3xRegister::GETDATA_POLLING_L;
            case Repeatability::Medium: return SSHT3xRegister::GETDATA_POLLING_M;
            case Repeatability::High:
            default:                    return SSHT3xRegister::GETDATA_POLLING_H;
        }
    }

    SSHT3xRegister periodicModeCommand(MeasureFrequency f, Repeatability r) {
        switch (f) {
            case MeasureFrequency::Hz0_5:
                switch (r) {
                    case Repeatability::Low:    return SSHT3xRegister::SETMODE_L_FREQUENCY_HALF_HZ;
                    case Repeatability::Medium: return SSHT3xRegister::SETMODE_M_FREQUENCY_HALF_HZ;
                    case Repeatability::High:
                    default:                    return SSHT3xRegister::SETMODE_H_FREQUENCY_HALF_HZ;
                }
            case MeasureFrequency::Hz1:
                switch (r) {
                    case Repeatability::Low:    return SSHT3xRegister::SETMODE_L_FREQUENCY_1_HZ;
                    case Repeatability::Medium: return SSHT3xRegister::SETMODE_M_FREQUENCY_1_HZ;
                    case Repeatability::High:
                    default:                    return SSHT3xRegister::SETMODE_H_FREQUENCY_1_HZ;
                }
            case MeasureFrequency::Hz2:
                switch (r) {
                    case Repeatability::Low:    return SSHT3xRegister::SETMODE_L_FREQUENCY_2_HZ;
                    case Repeatability::Medium: return SSHT3xRegister::SETMODE_M_FREQUENCY_2_HZ;
                    case Repeatability::High:
                    default:                    return SSHT3xRegister::SETMODE_H_FREQUENCY_2_HZ;
                }
            case MeasureFrequency::Hz4:
                switch (r) {
                    case Repeatability::Low:    return SSHT3xRegister::SETMODE_L_FREQUENCY_4_HZ;
                    case Repeatability::Medium: return SSHT3xRegister::SETMODE_M_FREQUENCY_4_HZ;
                    case Repeatability::High:
                    default:                    return SSHT3xRegister::SETMODE_H_FREQUENCY_4_HZ;
                }
            case MeasureFrequency::Hz10:
            default:
                switch (r) {
                    case Repeatability::Low:    return SSHT3xRegister::SETMODE_L_FREQUENCY_10_HZ;
                    case Repeatability::Medium: return SSHT3xRegister::SETMODE_M_FREQUENCY_10_HZ;
                    case Repeatability::High:
                    default:                    return SSHT3xRegister::SETMODE_H_FREQUENCY_10_HZ;
                }
        }
    }

    uint8_t computeCrc(const uint8_t *data,size_t len) {
        uint8_t crc = 0xFF;

        for (size_t i = 0; i < len; i ++) {
            crc ^= data[i];
            for (uint8_t bit = 8; bit > 0; --bit) {
                if (crc & 0x80) {
                    crc = (crc << 1) ^ 0x31;
                }else {
                    crc = crc << 1;
                }
            }
        } return crc;

    }

    Status sendCommand(const Bus& bus, uint8_t addr, SSHT3xRegister cmd) {
        auto buf = toBytes(cmd);
        if (!bus.write(bus.ctx, addr, buf.data(), buf.size())) return Status::I2cError;
        return Status::Ok;
    }

    Status readWords(const Bus &bus, uint8_t addr, uint16_t *outData, size_t len) {
        if (len ==0 || len > kMaxWords) return Status::BufferOverFlow;
        uint8_t rawData[kMaxWords * kBytesPerWord];
        const size_t rawLen = len * kBytesPerWord;

        if (!bus.read(bus.ctx, addr, rawData, rawLen)) return Status::I2cError;
        for (size_t i = 0; i < len; i ++) {
            const uint8_t* group = &rawData[i * kBytesPerWord];
            const uint8_t  msb   = group[0];
            const uint8_t  lsb   = group[1];
            const uint8_t  crc   = group[2];

            if (computeCrc(group, kDataBytes) != crc) return Status::CrcError;
            outData[i] = (msb << 8) | lsb;
        }
        return Status::Ok;
    }

    float convertTemperature(uint16_t raw) {
        return -45.0f + 175.0f * (static_cast<float>(raw) / 65535.0f);
    }

    float convertHumidity(uint16_t raw) {
        return 100.0f * (static_cast<float>(raw) / 65535.0f);
    }
} // namespace

    Status begin(const Bus& bus, uint8_t addr) {
        bus.delay(kPowerUpMs);
        (void)stopPeriodicMeasurement(bus, addr);
        if (const Status status = softReset(bus, addr); status != Status::Ok) return status;
        if (const Status status = clearStatus(bus, addr); status != Status::Ok) return status;

        uint32_t serialNumber{};
        if (const Status status = readSerialNumber(bus, addr, serialNumber); status != Status::Ok) return status;
        if (serialNumber == 0) return Status::DeviceNotFound;
        return Status::Ok;
    }

    Status softReset(const Bus& bus, uint8_t addr) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::SOFT_RESET); status != Status::Ok) return status;
        bus.delay(kSoftResetMs);
        sStatusRegister statusRegister{};
        if (const Status status = readStatusRegister(bus, addr, statusRegister); status != Status::Ok) return status;
        if (statusRegister.cmdStatus != 0) return Status::CommandFailed;
        return Status::Ok;
    }

    Status clearStatus(const Bus &bus, uint8_t addr) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::CLEAR_STATUS_REG); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);
        return Status::Ok;
    }

    Status readTemperatureAndHumidity(const Bus &bus, uint8_t addr, Measurements &out,
                                      Repeatability r, ClockStretch cs) {
        if (const Status status = sendCommand(bus, addr, singleShotCommand(r, cs)); status != Status::Ok) return status;
        if (cs == ClockStretch::Disabled) bus.delay(measurementTimeMs(r));

        uint16_t words[2];
        if (const Status status = readWords(bus, addr, words, 2); status != Status::Ok) return status;

        out.temperature = convertTemperature(words[0]);
        out.humidity    = convertHumidity(words[1]);
        return Status::Ok;
    }

    Status startPeriodicMeasurement(const Bus& bus, uint8_t addr, MeasureFrequency f, Repeatability r) {
        if (const Status status = sendCommand(bus, addr, periodicModeCommand(f, r)); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);
        return Status::Ok;
    }

    Status fetchPeriodicMeasurement(const Bus& bus, uint8_t addr, Measurements& out) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::GETDATA); status != Status::Ok) return status;

        uint16_t words[2];
        if (const Status status = readWords(bus, addr, words, 2); status != Status::Ok) return status;

        out.temperature = convertTemperature(words[0]);
        out.humidity    = convertHumidity(words[1]);
        return Status::Ok;
    }

    Status stopPeriodicMeasurement(const Bus& bus, uint8_t addr) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::STOP_PERIODIC_ACQUISITION_MODE); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);
        return Status::Ok;
    }

    Status setHeater(const Bus& bus, uint8_t addr, bool enable) {
        const SSHT3xRegister cmd = enable ? SSHT3xRegister::HEATER_ENABLE
                                          : SSHT3xRegister::HEATER_DISABLE;
        if (const Status status = sendCommand(bus, addr, cmd); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);
        return Status::Ok;
    }

    Status readStatusRegister(const Bus& bus, uint8_t addr, sStatusRegister& out) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::READ_STATUS_REG); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);
        uint16_t word;
        if (const Status status = readWords(bus, addr, &word, 1); status == Status::Ok) {
            memcpy(&out, &word, 2);
            return Status::Ok;
        }else return status;
    }

    Status readSerialNumber(const Bus &bus, uint8_t addr, uint32_t& out) {
        if (const Status status = sendCommand(bus, addr, SSHT3xRegister::READ_SERIAL_NUMBER); status != Status::Ok) return status;
        bus.delay(kCmdGapMs);

        uint16_t words[2];
        if (const Status status = readWords(bus, addr, words, 2); status != Status::Ok) return status;

        out = (static_cast<uint32_t>(words[0]) << 16) | words[1];
        return Status::Ok;
    }

}
