#ifndef DEBUG_LOG_H
#define DEBUG_LOG_H

#include "main.h"
#include <stdarg.h>
#include <stdint.h>

void DebugLog_Init(uint32_t baudrate);
void log_printf(const char *fmt, ...);

#endif /* DEBUG_LOG_H */
