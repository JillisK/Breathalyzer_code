#include <main.h>
#include <stdint.h>
#include <stdbool.h>
#include "terminal.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "usbd_cdc_if.h"
#include <stdarg.h>

#define TERMINAL_LINE_MAX 32

static char line[TERMINAL_LINE_MAX];   
static uint8_t idx;                    
static volatile bool lineReady;        
static volatile bool portOpened;       

extern USBD_HandleTypeDef hUsbDeviceFS;

static char txBuf[128];                

void Terminal_Init(void)
{
   // memset(line, 0, sizeof(line));
    idx = 0;
    lineReady = false;
}

// Called from the USB interrupt when the PC opens (DTR on) or closes (DTR off) the COM port
void Terminal_SetPortState(bool open)
{
    static bool wasOpen = false;

    if (open && !wasOpen)
    {
        portOpened = true;             
    }
    wasOpen = open;
}

// Returns true once after the PC opened the COM port
bool Terminal_PortOpened(void)
{
    if (!portOpened)
    {
        return false;
    }

    portOpened = false;
    return true;
}

void Terminal_RxBytes(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
    {
        char c = (char)buf[i];

        if (lineReady)
        {
            return;                     
        }

        if (c == '\r' || c == '\n')    
        {
            if (idx > 0)              
            {
                line[idx] = '\0';       
                lineReady = true;       
            }
        }
        else if (idx < TERMINAL_LINE_MAX - 1)
        {
            line[idx++] = c;            
        }
    }
}

bool Terminal_GetCommand(char *cmd, uint8_t *value)
{
    if (!lineReady) // wait for command 
    {
        return false;
    }


    *cmd   = line[0];                  
    int32_t parsed = atoi(&line[1]);   
    *value = (parsed >= 0 && parsed <= 255) ? (uint8_t)parsed : 0;   // range check

    idx = 0;                            
    lineReady = false;                  
    return true;                        
}

void Terminal_Print(const char *format, ...)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL)
    {
        return; // USB not connected                  
    }

    uint32_t start = HAL_GetTick();
    while (hcdc->TxState != 0)          
    {
        if (HAL_GetTick() - start > 10)
        {
            return;              
        }
    }

    va_list args;
    va_start(args, format);
    int32_t len = vsnprintf(txBuf, sizeof(txBuf), format, args);
    va_end(args);

    if (len <= 0)
    {
        return;                       
    }
    if (len >= (int32_t)sizeof(txBuf))
    {
        len = sizeof(txBuf) - 1;        
    }

    CDC_Transmit_FS((uint8_t *)txBuf, (uint16_t)len);
}


