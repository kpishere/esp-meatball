#pragma once

#include <Arduino.h>

void debugLogPrintf(const char* format, ...);
void debugLogPrintln(const char* text);
void debugLogPrintln(const __FlashStringHelper* text);
void flushDebugLog();
