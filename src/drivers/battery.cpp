#include "drivers/battery.h"

#include <driver/adc.h>
#include <esp_adc_cal.h>

#include "config.h"

constexpr adc1_channel_t   ADC_CHANNEL     = ADC1_CHANNEL_4;        // GPIO32
constexpr adc_atten_t      ADC_ATTENUATION = ADC_ATTEN_DB_12;       // 2.1 V at the pin for a full 12.6 V pack fits
constexpr adc_bits_width_t ADC_WIDTH       = ADC_WIDTH_BIT_12;
constexpr uint32_t         DEFAULT_VREF_MV = 1100;                  // used only if the chip has no factory value
static_assert(PIN_BATTERY_SENSE == 32, "ADC_CHANNEL above must be the channel of PIN_BATTERY_SENSE");

// Arduino's analogReadMilliVolts() works out the calibration at every call, which is too slow for the control task.
// Here it is done once.
static esp_adc_cal_characteristics_t calibration;

void batteryBegin() {
    adc1_config_width(ADC_WIDTH);
    adc1_config_channel_atten(ADC_CHANNEL, ADC_ATTENUATION);
    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTENUATION, ADC_WIDTH, DEFAULT_VREF_MV, &calibration);
}

float batteryRead() {
    const uint32_t pinMillivolts = esp_adc_cal_raw_to_voltage(adc1_get_raw(ADC_CHANNEL), &calibration);
    return pinMillivolts / 1000.0f * BATTERY_DIVIDER;
}
