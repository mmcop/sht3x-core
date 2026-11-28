# sht3x-core

Platform-independent C++17 driver for the Sensirion SHT3x humidity/temperature sensor, tested with the
DFRobot SEN0385 weatherproof probe (SHT31 inside) on a NUCLEO-F401RE.

The driver has no dependency on HAL, Arduino or any RTOS. Bus access goes through three function
pointers, so the same code runs on STM32 HAL, ESP-IDF, Zephyr, Linux i2c-dev, etc. The README also
covers the hardware side: I2C pull-ups on a 1 m cable and scope measurements of the bus.

---

## Hardware

### DFRobot SEN0385

An SHT31 on a small PCB inside a PE housing, with a ~1 m 4-wire cable. Only VCC, GND, SDA and SCL
leave the housing:

- **ADDR** is strapped on the module, the address is fixed at **0x44**.
- **nRESET** is not available. `begin()` uses the soft reset command instead.
- **ALERT** is not available, so the alert-limit commands are not implemented.

DFRobot gives -40 to 125 °C for the sensor, but the PE housing should be kept below ~80 °C.

### Wiring

![Wiring diagram](docs/images/wiring.svg)

| SEN0385 wire | NUCLEO-F401RE | Arduino header |
|--------------|---------------|----------------|
| Red (VCC)    | 3V3           | CN6-4 |
| Black (GND)  | GND           | CN6-6 |
| Green (SDA)  | PB4, I2C3_SDA | D5 |
| Yellow (SCL) | PA8, I2C3_SCL | D7 |

The sensor runs from 3.3 V, same level as the MCU, so no level shifting is needed.

---

## I2C bus

The bus runs at 400 kHz (Fast-mode). SDA and SCL are open-drain, so the rising edge is an RC charge
through the pull-up `Rp` into the total bus capacitance `Cb` (cable, pins, probe).

The sensor accepts 0 – 1000 kHz, and up to 400 kHz the bus must meet the I2C Fast-mode standard
(datasheet section 3.2). Limits from the SHT3x-DIS datasheet, Table 21:

| Parameter | Value |
|-----------|-------|
| fSCL | 0 – 1000 kHz |
| tR, rise time | max 300 ns |
| CB, bus capacitance | max 400 pF |
| VOL | max 0.4 V at 3 mA sink current |

### Pull-up

Lower limit, from the 3 mA sink current at VOL = 0.4 V:

```
Rp(min) = (VDD - VOL(max)) / IOL = (3.3 V - 0.4 V) / 3 mA = 967 Ω
```

Upper limit, from the rise time. tR is measured between 30 % and 70 % of VDD:

```
tR = 0.8473 · Rp · Cb        →        Rp(max) = 300 ns / (0.8473 · Cb)
```

| Cb     | Rp(max) |
|--------|---------|
| 100 pF | 3.54 kΩ |
| 200 pF | 1.77 kΩ |
| 400 pF | 885 Ω   |

The SEN0385 has pull-ups on its PCB: **Rp = 2.2 kΩ** (measured between SDA/SCL and VCC,
module unpowered). With only these on the 1 m cable, the rise time was ~390 ns, above the 300 ns
limit. An external 2.2 kΩ was added on each line on the breadboard at the MCU pins, in parallel
with the on-board ones, giving
**Rp = 1.1 kΩ**, which is above Rp(min) = 967 Ω.

Alternatively, the bus could run at 100 kHz (Standard-mode), where the rise time limit is
1000 ns; the on-board 2.2 kΩ alone (~390 ns) would then be enough, with no extra resistors.

The equivalent pull-up has to be recalculated for every setup (cable length, other devices and
their on-board pull-ups on the same bus).

### Measured

`Cb` of the cable is hard to estimate, so it is calculated back from the measured rise time.

Rise times are measured with manual cursors at approximately 30 % and 70 % of VDD, so the values
below are accurate to roughly ±10 %. Probe: 10x, short ground spring, at the MCU pins. The probe
adds 25 pF, which is included in the result.

SCL rising edge, Rp = 1.1 kΩ, 500 ns/div:

![SCL rise time](docs/images/scl_rise.png)

| Signal | tR (≈30–70 %) | Limit | Cb ≈ tR / (0.8473 · Rp) |
|--------|---------------|-------|-------------------------|
| SCL    | 180 ns        | 300 ns | ~190 pF |
| SDA    | 200 ns        | 300 ns | ~215 pF |

Both lines meet the 300 ns limit with at least 33 % margin. The calculated `Cb` (~200 pF, including the
25 pF probe) also explains the original problem: with 2.2 kΩ alone, tR ≈ 0.8473 · 2.2 kΩ · 200 pF
≈ 375 ns, close to the ~390 ns that was measured.

---

## Driver

### Porting

```cpp
struct Bus {
    bool (*write)(void* ctx, uint8_t addr, const uint8_t* data, size_t len);
    bool (*read)(void* ctx, uint8_t addr, uint8_t* data, size_t len);
    void (*delay)(uint32_t ms);
    void* ctx;
};
```

`addr` is the 7-bit address. `write`/`read` return `false` on NACK, timeout or bus error. `ctx` is
passed back untouched. STM32 HAL version from this project:

```cpp
struct I2cPort {
    I2C_HandleTypeDef* hi2c;
    uint32_t timeoutMs;
};

bool halI2cWrite(void* ctx, uint8_t addr, const uint8_t* data, size_t len) {
    auto* port = static_cast<I2cPort*>(ctx);
    return HAL_I2C_Master_Transmit(port->hi2c, addr << 1, const_cast<uint8_t*>(data),
                                   static_cast<uint16_t>(len), port->timeoutMs) == HAL_OK;
}
// halI2cRead: same with HAL_I2C_Master_Receive, delay: HAL_Delay

static I2cPort port{&hi2c3, 50};
static sht3x::Bus bus{halI2cWrite, halI2cRead, delay, &port};
```

`port` must outlive `bus`, the driver only keeps the pointer.

### Usage

```cpp
sht3x::Measurements m{};

// single shot
sht3x::begin(bus, sht3x::SHT3X_ADDR);
sht3x::readTemperatureAndHumidity(bus, sht3x::SHT3X_ADDR, m);

// periodic
sht3x::startPeriodicMeasurement(bus, sht3x::SHT3X_ADDR, sht3x::MeasureFrequency::Hz2);
sht3x::fetchPeriodicMeasurement(bus, sht3x::SHT3X_ADDR, m);   // at most at the selected rate
```

`begin()` sends break, soft reset and clear status, then reads the serial number to confirm the
device. The break is there because an MCU reset (e.g. after flashing) does not reset the sensor,
which may still be in periodic mode. The serial number command `0x3780` is not in the datasheet (v7);
it is the one used by the vendor drivers.

### Timing

From the SHT3x-DIS datasheet, Table 4 (2.4–5.5 V) and Table 5 (< 2.4 V). The driver values cover
both ranges, rounded up to whole milliseconds.

| Parameter | Max (≥ 2.4 V) | Max (< 2.4 V) | Driver |
|-----------|---------------|---------------|--------|
| tPU, power-up | 1 ms | 1.5 ms | 2 ms |
| tSR, soft reset | 1.5 ms | – | 2 ms |
| tMEAS low / medium / high | 4 / 6 / 15 ms | 4.5 / 6.5 / 15.5 ms | 5 / 7 / 16 ms |

After every command the sensor needs at least 1 ms before it accepts the next one (section 4); the
driver waits 1 ms.

- With clock stretching the driver does not wait; the sensor holds SCL low until the result is
  ready, so the `Bus` read timeout must be longer than tMEAS.
- In periodic mode, a fetch before new data is ready is NACKed and returned as `I2cError`. If the
  fetch rate equals the measurement rate, timer drift will cause an occasional NACK.
- Every received word is CRC-8 checked (poly 0x31, init 0xFF).

### Status codes

| Status | Meaning |
|--------|---------|
| `Ok` | Success |
| `I2cError` | NACK, timeout or bus error |
| `CrcError` | CRC mismatch on received data |
| `BufferOverFlow` | Read request larger than the driver buffer |
| `CommandFailed` | Command status bit set in the status register |
| `DeviceNotFound` | Serial number read back as 0 |

The driver keeps no state. After a bus or sensor error, calling `begin()` and
`startPeriodicMeasurement()` again re-initializes the sensor; bus recovery (e.g. after an I2C
peripheral lock-up) is left to the application.

Not implemented: alert limits, ART mode.

---

## Example application

`Core/Src/app_main.cpp` runs the sensor in 4 Hz periodic mode and fetches every 500 ms (TIM2
interrupt), so a fetch never comes before new data is ready. The result is printed over the
ST-LINK virtual COM port, 115200 8N1.

LD2 (PA5, TIM2_CH1): steady = running, blinking = sensor error.

## Build

CMake ≥ 3.22, Ninja, `arm-none-eabi-gcc`. Generated with STM32CubeMX.

```
cmake --preset Debug
cmake --build --preset Debug
```

`-u _printf_float` is set in `cmake/gcc-arm-none-eabi.cmake` for `%f` with newlib-nano.

```
Lib/          driver, the only part needed on another platform
Core/         CubeMX code + app_main.cpp
Drivers/      ST HAL / CMSIS
docs/images/  wiring diagram, scope captures
```

## References

- Sensirion, *SHT3x-DIS Datasheet*, Version 7, December 2022
- NXP, *UM10204 I2C-bus specification and user manual*
- DFRobot, [SEN0385 wiki](https://wiki.dfrobot.com/SHT31_Temperature_Humidity_Sensor_Weatherproof_SKU_SEN0385)
