#include "debug_log.h"

#include <CircularBuffer.hpp>
#include <stdarg.h>
#include <stdio.h>

namespace {

constexpr size_t LOG_LINE_SIZE = 128;

struct LogLine {
    char text[LOG_LINE_SIZE];
};

CircularBuffer<LogLine, 64> logLines;

void appendText(const char* text) {
    if (text == nullptr) {
        return;
    }

    LogLine line{};
    snprintf(line.text, sizeof(line.text), "%s", text);
    logLines.push(line);
}

} // namespace

void debugLogPrintf(const char* format, ...) {
    LogLine line{};
    va_list args;
    va_start(args, format);
    vsnprintf(line.text, sizeof(line.text), format, args);
    va_end(args);
    logLines.push(line);
}

void debugLogPrintln(const char* text) {
    appendText(text);
}

void debugLogPrintln(const __FlashStringHelper* text) {
    if (text == nullptr) {
        return;
    }

    LogLine line{};
    snprintf_P(line.text, sizeof(line.text), PSTR("%s"), reinterpret_cast<PGM_P>(text));
    logLines.push(line);
}

void flushDebugLog() {
    uint32_t start = millis();

    while (!logLines.isEmpty() && millis() - start < 10) {
        Serial.write(logLines.shift().text);
        Serial.write('\n');
    }
}