// Host mock of the Arduino API, just enough to run the firmware on a Mac/Linux
// as a "simulated ECU". Timing numbers from the simulator are NOT meaningful;
// only the UNO measurements count.
#ifndef HOST_SIM_ARDUINO_H
#define HOST_SIM_ARDUINO_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef uint8_t byte;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define LED_BUILTIN 13

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
unsigned long micros(void);
unsigned long millis(void);
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);

class HardwareSerial {
public:
    void begin(unsigned long baud);
    int available(void);
    int read(void);
    int availableForWrite(void);
    size_t write(uint8_t b);
    size_t write(const uint8_t *buf, size_t n);
    size_t print(const char *s);
};
extern HardwareSerial Serial;

#endif
