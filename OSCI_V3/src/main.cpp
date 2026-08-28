#include <Arduino.h>
#include <SPI.h>

#include <atomic>
#include <climits>
#include <cstring>

#include "ad7606_config.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/time.h"
#include "quadrature_encoder.pio.h"

namespace {

constexpr uint16_t FRAME_MAGIC = 0xA55A;
constexpr size_t CHANNEL_COUNT = 8;
constexpr size_t HX711_MEDIAN_WINDOW = 5;
// 4096 tramas proporcionan unos 409 ms de margen a 10 kS/s. Las pausas del
// planificador USB/Windows pueden superar facilmente los 12,8 ms que ofrecian
// las 256 entradas anteriores.
constexpr size_t RING_CAPACITY = 4096;  // Debe ser potencia de dos.
constexpr size_t RING_MASK = RING_CAPACITY - 1;

#pragma pack(push, 1)
struct SampleFrame {
  uint16_t magic;
  uint32_t sequence;
  int16_t channel[CHANNEL_COUNT];
  int32_t encoder_count;
  int32_t hx711_raw;
  uint32_t busy_timeouts;
  uint32_t buffer_overflows;
  uint16_t crc;
};
#pragma pack(pop)

static_assert(sizeof(SampleFrame) == 40, "Formato de trama inesperado");
static_assert((RING_CAPACITY & RING_MASK) == 0,
              "RING_CAPACITY debe ser potencia de dos");

SampleFrame ring_buffer[RING_CAPACITY];
std::atomic<uint32_t> write_index{0};
std::atomic<uint32_t> read_index{0};
std::atomic<bool> adc_ready{false};
std::atomic<bool> host_connected{false};
std::atomic<int32_t> hx711_raw{INT32_MIN};
int32_t hx711_recent[HX711_MEDIAN_WINDOW]{};
size_t hx711_recent_count = 0;
size_t hx711_recent_index = 0;
PIO encoder_pio = pio1;
uint encoder_state_machine = 0;

uint16_t crc16Ccitt(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length-- > 0) {
    crc ^= static_cast<uint16_t>(*data++) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1) ^ 0x1021U)
                            : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool waitForBusyLevel(bool level, uint32_t timeout_us) {
  const uint64_t deadline = time_us_64() + timeout_us;
  while (gpio_get(adc_config::PIN_BUSY) != level) {
    if (time_us_64() >= deadline) {
      return false;
    }
  }
  return true;
}

void startConversion() {
  gpio_put(adc_config::PIN_CONVST, true);
  busy_wait_us_32(1);  // Muy por encima de los 25 ns minimos.
  gpio_put(adc_config::PIN_CONVST, false);
}

bool readChannels(int16_t* channels) {
  uint8_t raw[CHANNEL_COUNT * 2]{};

  SPI.beginTransaction(
      SPISettings(adc_config::SPI_CLOCK_HZ, MSBFIRST, SPI_MODE2));
  gpio_put(adc_config::PIN_CS, false);
  SPI.transfer(raw, sizeof(raw));
  gpio_put(adc_config::PIN_CS, true);
  SPI.endTransaction();

  for (size_t i = 0; i < CHANNEL_COUNT; ++i) {
    const uint16_t value =
        (static_cast<uint16_t>(raw[2 * i]) << 8) | raw[2 * i + 1];
    channels[i] = static_cast<int16_t>(value);
  }
  return true;
}

void configureAd7606() {
  pinMode(adc_config::PIN_RANGE, OUTPUT);
  pinMode(adc_config::PIN_CONVST, OUTPUT);
  pinMode(adc_config::PIN_RESET, OUTPUT);
  pinMode(adc_config::PIN_BUSY, INPUT);
  pinMode(adc_config::PIN_CS, OUTPUT);

  digitalWrite(adc_config::PIN_RANGE, adc_config::RANGE_10V ? HIGH : LOW);
  digitalWrite(adc_config::PIN_CONVST, LOW);
  digitalWrite(adc_config::PIN_CS, HIGH);
  digitalWrite(adc_config::PIN_RESET, LOW);

  SPI.setRX(adc_config::PIN_MISO);
  SPI.setTX(NOPIN);  // El AD7606 clasico solo transmite por DOUTA.
  SPI.setSCK(adc_config::PIN_SCK);
  SPI.begin(false);  // CS controlado por software.

  delay(10);
  digitalWrite(adc_config::PIN_RESET, HIGH);
  delayMicroseconds(1);
  digitalWrite(adc_config::PIN_RESET, LOW);
  delayMicroseconds(10);
}

void configureEncoderPio() {
  encoder_state_machine = pio_claim_unused_sm(encoder_pio, true);
  pio_add_program(encoder_pio, &quadrature_encoder_program);
  quadrature_encoder_program_init(
      encoder_pio, encoder_state_machine, adc_config::PIN_ENCODER_A, 0);
}

int32_t readEncoderCount() {
  if constexpr (!adc_config::ENABLE_ENCODER) {
    return 0;
  }
  return quadrature_encoder_get_count(encoder_pio, encoder_state_machine);
}

void configureHx711() {
  pinMode(adc_config::PIN_HX711_SCK, OUTPUT);
  pinMode(adc_config::PIN_HX711_DT, INPUT);
  gpio_put(adc_config::PIN_HX711_SCK, false);
}

int32_t filterHx711Median(int32_t sample) {
  hx711_recent[hx711_recent_index] = sample;
  hx711_recent_index = (hx711_recent_index + 1) % HX711_MEDIAN_WINDOW;
  if (hx711_recent_count < HX711_MEDIAN_WINDOW) {
    ++hx711_recent_count;
  }

  int32_t ordered[HX711_MEDIAN_WINDOW]{};
  for (size_t i = 0; i < hx711_recent_count; ++i) {
    ordered[i] = hx711_recent[i];
  }
  for (size_t i = 1; i < hx711_recent_count; ++i) {
    const int32_t value = ordered[i];
    size_t position = i;
    while (position > 0 && ordered[position - 1] > value) {
      ordered[position] = ordered[position - 1];
      --position;
    }
    ordered[position] = value;
  }
  return ordered[hx711_recent_count / 2];
}

void readHx711IfReady() {
  if (gpio_get(adc_config::PIN_HX711_DT)) {
    return;
  }

  uint32_t value = 0;
  // El HX711 entra en power-down si SCK permanece alto mas de 60 us. Una
  // interrupcion USB en mitad de la lectura puede alargar el pulso y producir
  // una conversion espuria, por eso se protege solamente esta seccion corta.
  noInterrupts();
  for (uint8_t bit = 0; bit < 24; ++bit) {
    gpio_put(adc_config::PIN_HX711_SCK, true);
    busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
    value = (value << 1) | gpio_get(adc_config::PIN_HX711_DT);
    gpio_put(adc_config::PIN_HX711_SCK, false);
    busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
  }

  // Pulso 25: canal A, ganancia 128 para la conversion siguiente.
  gpio_put(adc_config::PIN_HX711_SCK, true);
  busy_wait_us_32(adc_config::HX711_CLOCK_HALF_PERIOD_US);
  gpio_put(adc_config::PIN_HX711_SCK, false);
  interrupts();

  if (value & 0x00800000U) {
    value |= 0xFF000000U;
  }
  const int32_t filtered = filterHx711Median(static_cast<int32_t>(value));
  hx711_raw.store(filtered, std::memory_order_relaxed);
}

}  // namespace

// Core 0: salida USB binaria.
void setup() {
  Serial.begin(2'000'000);
  configureHx711();
}

void loop() {
  readHx711IfReady();
  host_connected.store(static_cast<bool>(Serial), std::memory_order_release);

  const uint32_t read = read_index.load(std::memory_order_relaxed);
  const uint32_t write = write_index.load(std::memory_order_acquire);
  if (read == write) {
    tight_loop_contents();
    return;
  }

  const size_t available = Serial.availableForWrite();
  const size_t queued = write - read;
  const size_t contiguous = RING_CAPACITY - (read & RING_MASK);
  const size_t frame_count =
      min(min(queued, contiguous), available / sizeof(SampleFrame));
  if (frame_count == 0) {
    tight_loop_contents();
    return;
  }

  const auto* bytes = reinterpret_cast<const uint8_t*>(&ring_buffer[read & RING_MASK]);
  const size_t byte_count = frame_count * sizeof(SampleFrame);
  const size_t written = Serial.write(bytes, byte_count);
  read_index.store(read + written / sizeof(SampleFrame),
                   std::memory_order_release);
}

// Core 1: adquisicion a 10 kS/s (periodo de 100 us).
void setup1() {
  configureAd7606();
  if constexpr (adc_config::ENABLE_ENCODER) {
    configureEncoderPio();
  }
  adc_ready.store(true, std::memory_order_release);
}

void loop1() {
  static uint64_t next_sample_us = time_us_64() + adc_config::SAMPLE_PERIOD_US;
  static uint32_t period_remainder = 0;
  static uint32_t sequence = 0;
  static uint32_t busy_timeouts = 0;
  static uint32_t buffer_overflows = 0;

  if (!adc_ready.load(std::memory_order_acquire)) {
    return;
  }

  // No acumula datos antiguos mientras ningun programa tiene abierto el CDC.
  // Al conectar, el primer periodo comienza desde el instante actual.
  if (!host_connected.load(std::memory_order_acquire)) {
    next_sample_us = time_us_64() + adc_config::SAMPLE_PERIOD_US;
    period_remainder = 0;
    return;
  }

  busy_wait_until(from_us_since_boot(next_sample_us));
  next_sample_us += adc_config::SAMPLE_PERIOD_US;
  period_remainder += adc_config::SAMPLE_PERIOD_REMAINDER;
  if (period_remainder >= adc_config::SAMPLE_RATE_HZ) {
    ++next_sample_us;
    period_remainder -= adc_config::SAMPLE_RATE_HZ;
  }

  startConversion();
  if (!waitForBusyLevel(true, adc_config::BUSY_TIMEOUT_US) ||
      !waitForBusyLevel(false, adc_config::BUSY_TIMEOUT_US)) {
    ++busy_timeouts;
    ++sequence;
    return;
  }

  const uint32_t write = write_index.load(std::memory_order_relaxed);
  const uint32_t read = read_index.load(std::memory_order_acquire);
  if (write - read >= RING_CAPACITY) {
    ++buffer_overflows;
    ++sequence;
    return;
  }

  SampleFrame& frame = ring_buffer[write & RING_MASK];
  frame.magic = FRAME_MAGIC;
  frame.sequence = sequence++;
  readChannels(frame.channel);
  frame.encoder_count = readEncoderCount();
  frame.hx711_raw = hx711_raw.load(std::memory_order_relaxed);
  frame.busy_timeouts = busy_timeouts;
  frame.buffer_overflows = buffer_overflows;
  frame.crc = crc16Ccitt(reinterpret_cast<const uint8_t*>(&frame.sequence),
                        sizeof(frame) - sizeof(frame.magic) - sizeof(frame.crc));
  write_index.store(write + 1, std::memory_order_release);
}
