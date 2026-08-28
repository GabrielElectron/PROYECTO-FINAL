#include <Arduino.h>

#include <cstdint>

#include "ad7606_config.h"
#include "hardware/gpio.h"
#include "pico/time.h"

namespace {

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t HX711_TIMEOUT_MS = 1000;
constexpr size_t TARE_SAMPLES = 20;

int32_t offset = 0;
bool tare_requested = true;

bool waitUntilReady(uint32_t timeout_ms) {
  const uint64_t deadline = time_us_64() + timeout_ms * 1000ULL;
  while (gpio_get(adc_config::PIN_HX711_DT)) {
    if (time_us_64() >= deadline) {
      return false;
    }
    tight_loop_contents();
  }
  return true;
}

int32_t readHx711() {
  uint32_t value = 0;

  noInterrupts();
  for (uint8_t bit = 0; bit < 24; ++bit) {
    gpio_put(adc_config::PIN_HX711_SCK, true);
    busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
    value = (value << 1) | gpio_get(adc_config::PIN_HX711_DT);
    gpio_put(adc_config::PIN_HX711_SCK, false);
    busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
  }

  // Pulso 25: canal A, ganancia 128 para la proxima conversion.
  gpio_put(adc_config::PIN_HX711_SCK, true);
  busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
  gpio_put(adc_config::PIN_HX711_SCK, false);
  interrupts();

  if (value & 0x00800000U) {
    value |= 0xFF000000U;
  }
  return static_cast<int32_t>(value);
}

bool performTare() {
  int64_t sum = 0;
  for (size_t index = 0; index < TARE_SAMPLES; ++index) {
    if (!waitUntilReady(HX711_TIMEOUT_MS)) {
      return false;
    }
    sum += readHx711();
  }
  offset = static_cast<int32_t>(sum / static_cast<int64_t>(TARE_SAMPLES));
  return true;
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(adc_config::PIN_HX711_SCK, OUTPUT);
  pinMode(adc_config::PIN_HX711_DT, INPUT);
  gpio_put(adc_config::PIN_HX711_SCK, false);
}

void loop() {
  while (Serial.available()) {
    const char command = static_cast<char>(Serial.read());
    if (command == 't' || command == 'T') {
      tare_requested = true;
    }
  }

  if (tare_requested) {
    Serial.println("# Tarando; no coloque peso sobre la celda...");
    if (!performTare()) {
      Serial.println("# ERROR: HX711 no responde; revise DT y SCK");
      delay(500);
      return;
    }
    tare_requested = false;
    Serial.print("# Tara lista, offset=");
    Serial.println(offset);
    Serial.println("tiempo_ms,crudo,neto");
  }

  if (!waitUntilReady(HX711_TIMEOUT_MS)) {
    Serial.println("# ERROR: timeout esperando al HX711");
    return;
  }

  const int32_t raw = readHx711();
  Serial.print(millis());
  Serial.print(',');
  Serial.print(raw);
  Serial.print(',');
  Serial.println(raw - offset);
}
