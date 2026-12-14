#include "FDC1004.h"
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

extern I2C_HandleTypeDef hi2c1;

#define FDC_I2C_ADDR (0x50 << 1) // shifted left because 8 bit is expected

/*
 * CAPDAC = baseline capacitance / 3.125pF (integer, max 31), measured range is CAPDAC offset +/- 16 pF
 * IDC sensor on CIN1 measures ~9.6pF with CAPDAC 0, so CAPDAC = 9.6 / 3.125 = 3.07 ~ 3 (= 9.375pF offset)
 */
#define CAPDAC 3

typedef enum
{
    FDC_REG_MEAS1_MSB = 0x00,
    FDC_REG_MEAS1_LSB = 0x01,
    FDC_REG_MEAS2_MSB = 0x02,
    FDC_REG_MEAS2_LSB = 0x03,
    FDC_REG_MEAS3_MSB = 0x04,
    FDC_REG_MEAS3_LSB = 0x05,
    FDC_REG_MEAS4_MSB = 0x06,
    FDC_REG_MEAS4_LSB = 0x07,
    FDC_REG_CONF_MEAS1 = 0x08,
    FDC_REG_CONF_MEAS2 = 0x09,
    FDC_REG_CONF_MEAS3 = 0x0A,
    FDC_REG_CONF_MEAS4 = 0x0B,
    FDC_REG_FDC_CONF = 0x0C,
    FDC_REG_OFFSET_CAL_CIN1 = 0x0D,
    FDC_REG_OFFSET_CAL_CIN2 = 0x0E,
    FDC_REG_OFFSET_CAL_CIN3 = 0x0F,
    FDC_REG_OFFSET_CAL_CIN4 = 0x10,
    FDC_REG_GAIN_CAL_CIN1 = 0x11,
    FDC_REG_GAIN_CAL_CIN2 = 0x12,
    FDC_REG_GAIN_CAL_CIN3 = 0x13,
    FDC_REG_GAIN_CAL_CIN4 = 0x14,
    FDC_REG_MANUFACTURER_ID = 0xFE,
    FDC_REG_DEVICE_ID = 0xFF
} FDC_Registers;

typedef enum
{
    SAMPLE_RATE_100SS = 0b01,
    SAMPLE_RATE_200SS = 0b10,
    SAMPLE_RATE_400SS = 0b11,
} FDC_SampleRate;

typedef enum
{
    FDC_CIN1 = 0b000,
    FDC_CIN2 = 0b001,
    FDC_CIN3 = 0b010,
    FDC_CIN4 = 0b011,
    FDC_CAPDAC = 0b100,  // only valid for CHB
    FDC_DISABLED = 0b111 // only valid for CHB
} FDC_Channel;

static uint8_t capdacSetting[4]; // baseline per measurement
static FDC_Saturation lastSaturation[4]; // saturation of the last read result per measurement

#define FDC_RAW_MAX 0x7FFFFF  // 24-bit result clips here when the input is above CAPDAC + 16pF
#define FDC_RAW_MIN -0x800000 // 24-bit result clips here when the input is below CAPDAC - 16pF

static HAL_StatusTypeDef I2C_readData(uint8_t reg, uint8_t *rec_data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, FDC_I2C_ADDR, reg, 1, rec_data, len, 1000);
}

static HAL_StatusTypeDef I2C_writeData(uint8_t reg, uint8_t *send_data, uint16_t len)
{
    return HAL_I2C_Mem_Write(&hi2c1, FDC_I2C_ADDR, reg, 1, send_data, len, 1000);
}

static HAL_StatusTypeDef FDCSetConfig(FDC_SampleRate sampleRate)
{
    if (sampleRate < 1 || sampleRate > 3)
    {
        return HAL_ERROR;
    }

    uint8_t data[2] = {sampleRate << 2, 0x00};
    return I2C_writeData(FDC_REG_FDC_CONF, data, 2);
}

/*
 * channel A: FDC_CIN1..4
 * channel B: FDC_CIN1..4, FDC_CAPDAC, FDC_DISABLED
 * CAPDAC: 0-31, only valid if channel B = FDC_CAPDAC
 */
static HAL_StatusTypeDef FDCSetMeasurementConfig(FDC_MEASX measurementNumber, FDC_Channel channelA,
                                                 FDC_Channel channelB, uint8_t capdac)
{
    if (measurementNumber < 1 || measurementNumber > 4 || channelA > FDC_CIN4 ||
        (channelB > FDC_CAPDAC && channelB != FDC_DISABLED) ||
        (channelB <= FDC_CIN4 && channelB <= channelA) ||
        capdac > 31)
    {
        return HAL_ERROR;
    }

    uint16_t configValue = ((uint16_t)channelA << 13) | ((uint16_t)channelB << 10) | ((uint16_t)capdac << 5);

    uint8_t reg = FDC_REG_CONF_MEAS1 + (measurementNumber - 1);
    uint8_t data[2] = {configValue >> 8, configValue & 0xFF};
    HAL_StatusTypeDef status = I2C_writeData(reg, data, 2);
    if (status == HAL_OK)
    {
        capdacSetting[measurementNumber - 1] = (channelB == FDC_CAPDAC) ? capdac : 0;
    }
    return status;
}

// Diagnostics: configure a measurement as single-ended on any input (0 = CIN1 .. 3 = CIN4)
HAL_StatusTypeDef FDCConfigureSingleEnded(FDC_MEASX measurementNumber, uint8_t input, uint8_t capdac)
{
    if (input > FDC_CIN4)
    {
        return HAL_ERROR;
    }
    return FDCSetMeasurementConfig(measurementNumber, (FDC_Channel)input, FDC_CAPDAC, capdac);
}

HAL_StatusTypeDef FDCInit(void)
{
    HAL_StatusTypeDef status1, status2, status3, status4;
    // default: each measurement = CIN1 single-ended with CAPDAC offset
    status1 = FDCSetMeasurementConfig(MEAS_1, FDC_CIN1, FDC_CAPDAC, CAPDAC);
    status2 = FDCSetMeasurementConfig(MEAS_2, FDC_CIN1, FDC_CAPDAC, CAPDAC);
    status3 = FDCSetMeasurementConfig(MEAS_3, FDC_CIN1, FDC_CAPDAC, CAPDAC);
    status4 = FDCSetMeasurementConfig(MEAS_4, FDC_CIN1, FDC_CAPDAC, CAPDAC);
    if (status1 != HAL_OK || status2 != HAL_OK || status3 != HAL_OK || status4 != HAL_OK)
    {
        return HAL_ERROR;
    }
    status1 = FDCSetConfig(SAMPLE_RATE_100SS); // 100S/s for the least noise and highest resolution
    if (status1 != HAL_OK)
    {
        return status1;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef FDCWriteTrigger(bool repeat, uint8_t measBits)
{
    uint8_t data[2];
    HAL_StatusTypeDef status = I2C_readData(FDC_REG_FDC_CONF, data, 2);
    if (status != HAL_OK)
    {
        return status;
    }

    // Keeps sample rate
    data[0] &= 0x0C;
    if (repeat)
    {
        data[0] |= 0x01;
    }
    data[1] = measBits;
    return I2C_writeData(FDC_REG_FDC_CONF, data, 2);
}

HAL_StatusTypeDef FDCTriggerMeasurement(FDC_MEASX measurementNumber)
{
    if (measurementNumber < 1 || measurementNumber > 4)
    {
        return HAL_ERROR;
    }

    return FDCWriteTrigger(false, 1 << (8 - measurementNumber));
}

/*
 * Repeated measurements: REPEAT = 1
 * measurementEnableMask:
 * 0x01 = enable MEAS_1
 * 0x02 = enable MEAS_2
 * 0x04 = enable MEAS_3
 * 0x08 = enable MEAS_4
 * 0x00 = stop repeated measurements
 */
HAL_StatusTypeDef FDCStartRepeatMeasurement(uint8_t measurementEnableMask)
{
    if (measurementEnableMask > 0x0F)
    {
        return HAL_ERROR;
    }

    // MEAS_1 is bit 7, MEAS_4 is bit 4, so reverse the mask order
    uint8_t measBits = ((measurementEnableMask & 0x01) << 7) | ((measurementEnableMask & 0x02) << 5) |
                       ((measurementEnableMask & 0x04) << 3) | ((measurementEnableMask & 0x08) << 1);

    return FDCWriteTrigger(measurementEnableMask != 0, measBits);
}

HAL_StatusTypeDef FDCGetMeasurementStatus(FDC_MEASX measurementNumber, bool *completed)
{
    if (measurementNumber < 1 || measurementNumber > 4)
    {
        return HAL_ERROR;
    }

    uint8_t statusReg[2];
    HAL_StatusTypeDef status = I2C_readData(FDC_REG_FDC_CONF, statusReg, 2);
    if (status != HAL_OK)
    {
        return status;
    }

    *completed = (statusReg[1] & (1 << (4 - measurementNumber))) != 0;

    return status;
}

static HAL_StatusTypeDef FDCReadRawMeasurement(FDC_MEASX measurementNumber, int32_t *rawMeasurementValue)
{
    if (measurementNumber < 1 || measurementNumber > 4)
    {
        return HAL_ERROR;
    }

    uint8_t msbReg = FDC_REG_MEAS1_MSB + (measurementNumber - 1) * 2;
    uint8_t lsbReg = FDC_REG_MEAS1_LSB + (measurementNumber - 1) * 2;

    uint8_t msb[2], lsb[2];
    HAL_StatusTypeDef status;

    // Must read lower register first, as per datasheet recommendation
    status = I2C_readData(msbReg, msb, 2);
    if (status != HAL_OK)
    {
        return status;
    }

    status = I2C_readData(lsbReg, lsb, 2);
    if (status != HAL_OK)
    {
        return status;
    }

    // MSB register = bits [23:8], upper byte of LSB register = bits [7:0], lower byte is always 0
    uint32_t temp = ((uint32_t)msb[0] << 24) | ((uint32_t)msb[1] << 16) | ((uint32_t)lsb[0] << 8);
    *rawMeasurementValue = (int32_t)temp >> 8;

    return status;
}

HAL_StatusTypeDef FDCGetCapacitance(FDC_MEASX measurementNumber, float *capacitanceValue_pF)
{
    int32_t rawValue;
    HAL_StatusTypeDef status = FDCReadRawMeasurement(measurementNumber, &rawValue);
    if (status != HAL_OK)
    {
        return status;
    }

    // Convert raw value to capacitance in pF
    // pF = value / 524288.0f + CAPDAC * 3.125f
    *capacitanceValue_pF = (float)rawValue / 524288.0f + capdacSetting[measurementNumber - 1] * 3.125f;

    if (rawValue >= FDC_RAW_MAX)
    {
        lastSaturation[measurementNumber - 1] = FDC_SATURATED_HIGH;
    }
    else if (rawValue <= FDC_RAW_MIN)
    {
        lastSaturation[measurementNumber - 1] = FDC_SATURATED_LOW;
    }
    else
    {
        lastSaturation[measurementNumber - 1] = FDC_NOT_SATURATED;
    }
    return status;
}

// Saturation of the last result read with FDCGetCapacitance
FDC_Saturation FDCGetSaturation(FDC_MEASX measurementNumber)
{
    if (measurementNumber < 1 || measurementNumber > 4)
    {
        return FDC_NOT_SATURATED;
    }
    return lastSaturation[measurementNumber - 1];
}
