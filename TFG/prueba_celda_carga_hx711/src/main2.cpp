#include <Arduino.h>

// =====================================================
// HX711
// =====================================================

const uint8_t PIN_DOUT = 3;
const uint8_t PIN_SCK  = 2;

// =====================================================
// REGISTRO BINARIO USB
// =====================================================

struct __attribute__((packed)) Registro
{
    uint32_t contador;
    int32_t hx711;
    uint32_t hx_seq;
};

const uint16_t REGISTROS_POR_BLOQUE = 128;

Registro buffer_tx[REGISTROS_POR_BLOQUE];

// =====================================================
// VARIABLES
// =====================================================

uint32_t contador_usb = 0;

int32_t ultimo_hx711 = 0;

uint32_t contador_hx = 0;

// =====================================================
// LEER HX711 SOLO SI HAY DATO NUEVO
// NO BLOQUEA ESPERANDO DOUT
// =====================================================

bool leerHX711_no_bloqueante(int32_t &valor)
{
    // Si DOUT está HIGH todavía no hay conversión nueva
    if (digitalRead(PIN_DOUT) == HIGH)
    {
        return false;
    }

    uint32_t dato = 0;

    // Proteger los pulsos del HX711
    noInterrupts();

    for (int i = 0; i < 24; i++)
    {
        digitalWrite(PIN_SCK, HIGH);
        delayMicroseconds(1);

        dato <<= 1;

        if (digitalRead(PIN_DOUT))
        {
            dato++;
        }

        digitalWrite(PIN_SCK, LOW);
        delayMicroseconds(1);
    }

    // Pulso 25
    // Canal A, ganancia 128

    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(1);

    digitalWrite(PIN_SCK, LOW);
    delayMicroseconds(1);

    interrupts();

    // Extensión de signo 24 -> 32 bits

    if (dato & 0x800000)
    {
        dato |= 0xFF000000;
    }

    valor = (int32_t)dato;

    return true;
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
    Serial.begin(2000000);

    pinMode(PIN_DOUT, INPUT);
    pinMode(PIN_SCK, OUTPUT);

    digitalWrite(PIN_SCK, LOW);

    delay(1000);

    // Obtener la primera lectura válida antes de transmitir

    uint32_t inicio = millis();

    while (millis() - inicio < 1000)
    {
        int32_t lectura;

        if (leerHX711_no_bloqueante(lectura))
        {
            ultimo_hx711 = lectura;
            contador_hx++;
            break;
        }
    }
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
    // -------------------------------------------------
    // Revisar si HX711 tiene una nueva conversión
    // -------------------------------------------------

    int32_t nueva_lectura;

    if (leerHX711_no_bloqueante(nueva_lectura))
    {
        ultimo_hx711 = nueva_lectura;
        contador_hx++;
    }

    // -------------------------------------------------
    // Preparar bloque USB
    // -------------------------------------------------

    for (uint16_t i = 0; i < REGISTROS_POR_BLOQUE; i++)
    {
        buffer_tx[i].contador = contador_usb++;

        buffer_tx[i].hx711 = ultimo_hx711;

        buffer_tx[i].hx_seq = contador_hx;
    }

    // -------------------------------------------------
    // Transmitir bloque binario
    // -------------------------------------------------

    Serial.write(
        reinterpret_cast<uint8_t *>(buffer_tx),
        sizeof(buffer_tx)
    );
}