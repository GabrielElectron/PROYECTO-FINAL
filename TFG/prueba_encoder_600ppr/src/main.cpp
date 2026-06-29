#include <Arduino.h>

#define PIN_ENC_A 15
#define PIN_ENC_B 16

// Encoder 600 PPR.
// En cuadratura x4: 600 * 4 = 2400 cuentas por vuelta.
#define COUNTS_PER_REV 2400.0

volatile long encoderCount = 0;
volatile uint8_t lastState = 0;

unsigned long lastPrint = 0;
long lastCount = 0;

void encoderISR() {
  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);

  uint8_t state = (a << 1) | b;

  if (
    (lastState == 0b00 && state == 0b01) ||
    (lastState == 0b01 && state == 0b11) ||
    (lastState == 0b11 && state == 0b10) ||
    (lastState == 0b10 && state == 0b00)
  ) {
    encoderCount++;
  }
  else if (
    (lastState == 0b00 && state == 0b10) ||
    (lastState == 0b10 && state == 0b11) ||
    (lastState == 0b11 && state == 0b01) ||
    (lastState == 0b01 && state == 0b00)
  ) {
    encoderCount--;
  }

  lastState = state;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Si usás resistencias externas a 3.3V, también puede ser INPUT.
  // Para probar, INPUT_PULLUP ayuda.
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);
  lastState = (a << 1) | b;

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  Serial.println("Lectura de encoder iniciada");
  Serial.println("A = GP15");
  Serial.println("B = GP16");
  Serial.println("600 PPR -> 2400 cuentas/vuelta en x4");
}

void loop() {
  unsigned long now = millis();

  if (now - lastPrint >= 500) {
    noInterrupts();
    long count = encoderCount;
    interrupts();

    long delta = count - lastCount;
    lastCount = count;

    float dt = 0.5;
    float vueltas = count / COUNTS_PER_REV;
    float rpm = ((float)delta / COUNTS_PER_REV) / dt * 60.0;

    Serial.print("Cuenta: ");
    Serial.print(count);

    Serial.print(" | Delta: ");
    Serial.print(delta);

    Serial.print(" | Vueltas: ");
    Serial.print(vueltas, 3);

    Serial.print(" | RPM: ");
    Serial.println(rpm, 2);

    lastPrint = now;
  }
}