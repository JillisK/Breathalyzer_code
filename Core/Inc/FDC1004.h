#ifndef FDC1004_H
#define FDC1004_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    MEAS_1 = 1,
    MEAS_2 = 2,
    MEAS_3 = 3,
    MEAS_4 = 4

} FDC_MEASX;

typedef enum
{
    FDC_NOT_SATURATED = 0,
    FDC_SATURATED_HIGH, // input above CAPDAC offset + 16pF, raise CAPDAC
    FDC_SATURATED_LOW   // input below CAPDAC offset - 16pF, lower CAPDAC
} FDC_Saturation;

// Initialisation
HAL_StatusTypeDef FDCInit(void);
HAL_StatusTypeDef FDCConfigureSingleEnded(FDC_MEASX measurementNumber, uint8_t input, uint8_t capdac);

// Triggering measurements
HAL_StatusTypeDef FDCTriggerMeasurement(FDC_MEASX measurementNumber);
HAL_StatusTypeDef FDCStartRepeatMeasurement(uint8_t measurementEnableMask);

// Sample status
HAL_StatusTypeDef FDCGetMeasurementStatus(FDC_MEASX measurementNumber, bool *completed);

// Reading results
HAL_StatusTypeDef FDCGetCapacitance(FDC_MEASX measurementNumber, float *capacitanceValue_pF);
FDC_Saturation FDCGetSaturation(FDC_MEASX measurementNumber);

#endif // FDC1004_H
