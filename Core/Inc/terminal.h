#ifndef TERMINAL_H
#define TERMINAL_H

#include <stdint.h>
#include <stdbool.h>


void Terminal_Init(void);
void Terminal_RxBytes(uint8_t *buf, uint32_t len);
void Terminal_SetPortState(bool open);
bool Terminal_PortOpened(void);
bool Terminal_GetCommand(char *cmd, uint8_t *value);
void Terminal_Print(const char *format, ...);

#endif /* TERMINAL_H */
