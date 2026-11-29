// Declaration-only Arduino stub for compile checks with clang --target=avr.
// Not linked; the real build uses arduino-cli + avr-gcc.
#ifndef AVRCHECK_ARDUINO_H
#define AVRCHECK_ARDUINO_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define LED_BUILTIN 13
#define RAMEND 0x8FF
#define _BV(b) (1u << (b))
#define WDIE 6
extern volatile uint8_t MCUSR, WDTCSR, TIMSK1, ADMUX, ADCSRA;
#define REFS0 6
#define ADSC 6
void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
int digitalRead(uint8_t);
int analogRead(uint8_t);
unsigned long micros(void);
unsigned long millis(void);
class HardwareSerial {
public:
    void begin(unsigned long);
    int available(void);
    int read(void);
    int availableForWrite(void);
    size_t write(uint8_t);
    size_t write(const uint8_t *, size_t);
};
extern HardwareSerial Serial;
#endif
