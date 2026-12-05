//AI-only UART stand-in. Never included by PlatformIO firmware.
#ifndef AI_ARDUINO_H
#define AI_ARDUINO_H
#include <stdint.h>
#include <stddef.h>
#include <string>
struct AiSerial {
    std::string input, output;
    int capacity = 64;
    unsigned long baud = 0;
    void begin(unsigned long rate) { baud = rate; }
    int availableForWrite(void) { return capacity; }
    int available(void) { return (int)input.size(); }
    int read(void) { if (input.empty()) return -1; int c = (unsigned char)input[0]; input.erase(0,1); return c; }
    size_t write(const uint8_t *p, size_t n) { output.append((const char *)p,n); return n; }
};
extern AiSerial Serial;
#endif
