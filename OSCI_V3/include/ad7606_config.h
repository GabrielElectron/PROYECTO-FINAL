#pragma once

#include <Arduino.h>

namespace adc_config {

constexpr uint8_t PIN_RANGE = 12;
constexpr uint8_t PIN_CONVST = 13;
constexpr uint8_t PIN_RESET = 14;
constexpr uint8_t PIN_BUSY = 15;
constexpr uint8_t PIN_MISO = 16;  // DOUTA en el AD7606
constexpr uint8_t PIN_CS = 17;
constexpr uint8_t PIN_SCK = 18;   // RD/SCLK en el AD7606
constexpr uint8_t PIN_MOSI = 19;  // No se usa en el AD7606 clasico

constexpr uint8_t PIN_ENCODER_A = 6;
constexpr uint8_t PIN_ENCODER_B = 7;
constexpr uint8_t PIN_HX711_SCK = 2;
constexpr uint8_t PIN_HX711_DT = 3;
constexpr uint32_t ENCODER_PPR = 600;
constexpr uint32_t ENCODER_COUNTS_PER_REV = ENCODER_PPR * 4;

constexpr uint32_t SAMPLE_RATE_HZ = 10'000;
constexpr uint32_t SAMPLE_PERIOD_US = 1'000'000 / SAMPLE_RATE_HZ;
constexpr uint32_t SAMPLE_PERIOD_REMAINDER = 1'000'000 % SAMPLE_RATE_HZ;
constexpr uint32_t SPI_CLOCK_HZ = 10'000'000;
constexpr uint32_t BUSY_TIMEOUT_US = 40;

// true: +-10 V; false: +-5 V (AD7606 clasico).
constexpr bool RANGE_10V = true;

static_assert(SAMPLE_RATE_HZ <= 1'000'000,
              "La frecuencia no puede superar la resolucion del temporizador");

}  // namespace adc_config
