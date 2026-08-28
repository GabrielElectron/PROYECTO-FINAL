#pragma once

#include <Arduino.h>

namespace adc_config {

constexpr uint8_t PIN_RANGE = 12;       //RANGE----> PIN1 LVC245 ----> GPIO12 (16) -----> BORNE4 HORIZ. INFERIOR
constexpr uint8_t PIN_CONVST = 13;      // CONVST ----> GPIO13 (17)
constexpr uint8_t PIN_RESET = 14;       // RST -----> GPIO14 (19)
constexpr uint8_t PIN_BUSY = 15;        // BUSY -----> PIN2 LVC245 -----> PIN18 LVC245 -----> GPIO 15 (20)
constexpr uint8_t PIN_MISO = 16;  // DOUTA en el AD7606  // D7 -----> PIN 3 LVC245 -----> PIN17 LVC245 -----> GPIO16 (21)
constexpr uint8_t PIN_CS = 19;          // CS ------> GPIO 19 (25) XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX ACA HAY UN ERROR!!!!
                                        // GPIO17 -----> PIN 16 LVC245 -----> PIN 5 LVC245 -----> D6 (DOUTB)


//constexpr uint8_t PIN_CS = 19;
constexpr uint8_t PIN_SCK = 18;   // RD/SCLK en el AD7606   // RD ------> GPIO 18 (PIN 24)
//constexpr uint8_t PIN_MOSI = 19;  // No se usa en el AD7606 clasico

constexpr uint8_t PIN_ENCODER_A = 6;
constexpr uint8_t PIN_ENCODER_B = 7;
// El encoder se cuenta mediante PIO, sin interrupciones de CPU.
constexpr bool ENABLE_ENCODER = true;
constexpr uint8_t PIN_HX711_SCK = 10;
constexpr uint8_t PIN_HX711_DT = 9;
// Semiperiodo del reloj del HX711. Veinte microsegundos producen pulsos bien
// visibles en el osciloscopio (~25 kHz) y mantienen SCK muy por debajo de los
// 60 us en alto que activan el modo power-down.
constexpr uint32_t HX711_CLOCK_HALF_PERIOD_US = 20;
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
