#include <Arduino.h>
#include "io.h"
#include "../config.h"

static bool s_hb;

void io_init(void)
{
    pinMode(PIN_BRAKE, INPUT_PULLUP);
    pinMode(PIN_CRUISE_SET, INPUT_PULLUP);
    pinMode(PIN_CRUISE_CANCEL, INPUT_PULLUP);
    pinMode(PIN_MIL, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_HEARTBEAT, OUTPUT);
    digitalWrite(PIN_MIL, LOW);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_HEARTBEAT, LOW);
    s_hb = false;
}

uint16_t io_adc_read(uint8_t pin)
{
#if defined(__AVR__)
    /* Discharge the ADC sample-and-hold capacitor by converting the internal
     * 0 V channel first. Otherwise a floating (disconnected) input reads the
     * voltage of the previously converted channel ("ghosting") and an open
     * wire can look like a valid signal. Costs one extra ~112 us conversion. */
    ADMUX = (uint8_t)(_BV(REFS0) | 0x0Fu);
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) { }
#endif
    return (uint16_t)analogRead(pin);   /* ~112 us at the default 125 kHz ADC clock */
}

bool io_button_pressed(uint8_t pin)
{
    return digitalRead(pin) == LOW;
}

void io_mil_set(bool on)
{
    digitalWrite(PIN_MIL, on ? HIGH : LOW);
}

void io_buzzer_set(bool on)
{
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

void io_heartbeat_toggle(void)
{
    s_hb = !s_hb;
    digitalWrite(PIN_HEARTBEAT, s_hb ? HIGH : LOW);
}
