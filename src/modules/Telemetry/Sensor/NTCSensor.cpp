#include "configuration.h"

#if !MESHTASTIC_EXCLUDE_ENVIRONMENTAL_SENSOR && defined(ARCH_ESP32)

#include "../mesh/generated/meshtastic/telemetry.pb.h"
#include "NTCSensor.h"
#include "TelemetrySensor.h"
#include <esp_adc_cal.h>

#define NTC_PIN_1 GPIO_NUM_2
#define NTC_PIN_2 GPIO_NUM_3
#define R_KNOWN 10000.0
#define R0 10000.0
#define T0 298.15
#define BETA 3950.0

NTCSensor::NTCSensor() : TelemetrySensor(meshtastic_TelemetrySensorType_SENSOR_UNSET, "NTC") {}

bool NTCSensor::initDevice(TwoWire *bus, ScanI2C::FoundDevice *dev)
{
    analogReadResolution(12);
    status = 1;
    initialized = true;
    return true;
}

float NTCSensor::readTemperature(uint8_t pin)
{
    int adc = analogRead(pin);

    if (adc == 0 || adc >= 4095)
        return NAN;

    float r_ntc = R_KNOWN * (4095.0 / adc - 1.0);
    float t_kelvin = 1.0 / (1.0 / T0 + (1.0 / BETA) * log(r_ntc / R0));

    return t_kelvin - 273.15;
}

bool NTCSensor::getMetrics(meshtastic_Telemetry *measurement)
{
    float temp1 = readTemperature(NTC_PIN_1);
    float temp2 = readTemperature(NTC_PIN_2);

    // Set temperature field if not already set by another sensor
    if (!measurement->variant.environment_metrics.has_temperature && !isnan(temp1)) {
        measurement->variant.environment_metrics.has_temperature = true;
        measurement->variant.environment_metrics.temperature = temp1;
    }

    // Set soil_temperature field
    if (!isnan(temp2)) {
        measurement->variant.environment_metrics.has_soil_temperature = true;
        measurement->variant.environment_metrics.soil_temperature = temp2;
    }

    return true;
}

#endif
