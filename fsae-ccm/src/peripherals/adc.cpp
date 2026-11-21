// Anteater Electric Racing, 2025

#include "adc.h"
#include "utils/utils.h"
#include "vehicle/comms/telemetry.h"
#include "vehicle/devices/apps.h"
#include "vehicle/devices/bse.h"
#include "vehicle/devices/linpots.h"
#include "vehicle/devices/thermal.h"
#include "vehicle/faults.h"
#include "vehicle/vcu.h"
#include "wdt.h"

#include <ADC.h>
#include <Arduino.h>
#include <arduino_freertos.h>
#include <chrono>
#include <stdint.h>

/* Reference CCM PCB for what A0-A9 correspond to */
enum SensorIndexesADC0 {    // TODO: Update with real values
    THERMISTOR_1_INDEX = 0, // A0
    APPS_1_INDEX = 7,
    APPS_2_INDEX = 9, // A4
    BSE_1_INDEX = 6,
    BSE_2_INDEX = 8,
    SUSP_TRAV_LINPOT1 =  2,
    SUSP_TRAV_LINPOT2 = 3,
    SUSP_TRAV_LINPOT3 = 4,
    SUSP_TRAV_LINPOT4 = 5,
    THERMISTOR_2_INDEX = 10, // A1
    THERMISTOR_3_INDEX,      // A2
    THERMISTOR_4_INDEX       // A3
};

enum SensorIndexesADC1 { // TODO: Update with real values
    APPS_1_INDEX2,
    APPS_2_INDEX2,
    BSE_1_INDEX2,
    BSE_2_INDEX2,
    SUSP_TRAV_LINPOT12,
    SUSP_TRAV_LINPOT22,
    SUSP_TRAV_LINPOT32,
    SUSP_TRAV_LINPOT42
};
uint16_t adc0Pins[SENSOR_PIN_AMT_ADC0] = {A0, A1, A2, A3, A4,
                                          A5, A6, A7, A8, A9};
uint16_t adc0Reads[SENSOR_PIN_AMT_ADC0];

uint16_t adc1Pins[SENSOR_PIN_AMT_ADC1] = {A7, A6, A5, A4, A3, A2, A1, A0};
uint16_t adc1Reads[SENSOR_PIN_AMT_ADC1];

static TickType_t lastWakeTime;

ADC *adc = new ADC();

float APPS1_REST_ADC = 0.0F;
float APPS2_REST_ADC = 0.0F;

float BSE_MIN_V1 = 0.0F;
float BSE_MIN_V2 = 0.0F;
float BSE_MIN_PSI1 = 0.0F;
float BSE_MIN_PSI2 = 0.0F;

float BRAKE_LIGHT_AVG_THRESHOLD = 0.0F;

void ADC_Init() {
    // ADC 0
    adc->adc0->setAveraging(ADC_AVERAGING);   // set number of averages
    adc->adc0->setResolution(ADC_RESOLUTION); // set bits of resolution
    adc->adc0->setConversionSpeed(
        ADC_CONVERSION_SPEED::LOW_SPEED); // change the conversion speed
    adc->adc0->setSamplingSpeed(
        ADC_SAMPLING_SPEED::LOW_SPEED); // change the sampling speed

    // ADC 1
    adc->adc1->setAveraging(ADC_AVERAGING);   // set number of averages
    adc->adc1->setResolution(ADC_RESOLUTION); // set bits of resolution
    adc->adc1->setConversionSpeed(
        ADC_CONVERSION_SPEED::LOW_SPEED); // change the conversion speed
    adc->adc1->setSamplingSpeed(
        ADC_SAMPLING_SPEED::LOW_SPEED); // change the sampling speed

    float apps1Sum = 0;
    float apps2Sum = 0;
    float bseSum1 = 0;
    float bseSum2 = 0;

    constexpr uint16_t samples = 500;
    static bool calibrated = false;
    delay(5000);
    if (!calibrated) {
        for (uint16_t i = 0; i < samples; i++) {
            apps1Sum += adc->adc0->analogRead(adc0Pins[APPS_1_INDEX]);
            apps2Sum += adc->adc0->analogRead(adc0Pins[APPS_2_INDEX]);
            bseSum1 += adc->adc0->analogRead(adc0Pins[BSE_1_INDEX]);
            bseSum2 += adc->adc0->analogRead(adc0Pins[BSE_2_INDEX]);
            if((i % 20) == 0){
                Serial.print("APPS 1: ");
                Serial.print(adc->adc0->analogRead(adc0Pins[APPS_1_INDEX]));
                Serial.print(" |  APPS 2: ");
                Serial.println(adc->adc0->analogRead(adc0Pins[APPS_2_INDEX]));
            }

        }

        APPS1_REST_ADC = (apps1Sum/samples);
        APPS2_REST_ADC = (apps2Sum / samples);
        // Serial.print("APPS1 Calibrated: ");
        // Serial.print(APPS1_REST_ADC);
        // Serial.print(" |   APPS2 Calibrated: ");
        // Serial.println(APPS2_REST_ADC);
        bseSum1 /= samples;
        bseSum2 /= samples;

        BSE_MIN_V1 = ADC_VALUE_TO_VOLTAGE(bseSum1, ADC_VOLTAGE_DIVIDER);
        BSE_MIN_V2 = ADC_VALUE_TO_VOLTAGE(bseSum2, ADC_VOLTAGE_DIVIDER);
        BSE_MIN_PSI1 = BSE_VOLTAGE_TO_PSI(BSE_MIN_V1);
        BSE_MIN_PSI2 = BSE_VOLTAGE_TO_PSI(BSE_MIN_V2); // this lowks doesnt do anything rn for some reason only this converts to psi and not the actual bse reading
        BRAKE_LIGHT_AVG_THRESHOLD = ((BSE_MIN_V1 + BSE_MIN_V2) / 2.0F + 0.40f);
        // BRAKE_LIGHT_AVG_THRESHOLD = 1.07;
        calibrated = true;
    }
}

void threadADC(void *pvParameters) {
    lastWakeTime = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&lastWakeTime, TICKTYPE_FREQUENCY);
        adc_last_run_tick = xTaskGetTickCount(); // Update Wdt tick
        for (uint16_t currentIndexADC0 = 0;
             currentIndexADC0 < SENSOR_PIN_AMT_ADC0; ++currentIndexADC0) {
            uint16_t currentPinADC0 = adc0Pins[currentIndexADC0];
            uint16_t adcRead = adc->adc0->analogRead(currentPinADC0);
            adc0Reads[currentIndexADC0] = adcRead;
        }

        for (uint16_t currentIndexADC1 = 0;
             currentIndexADC1 < SENSOR_PIN_AMT_ADC1; ++currentIndexADC1) {
            uint16_t currentPinADC1 = adc1Pins[currentIndexADC1];
            uint16_t adcRead = adc->adc1->analogRead(currentPinADC1);
            adc1Reads[currentIndexADC1] = adcRead;
        }
        APPS_UpdateData(adc0Reads[APPS_1_INDEX], adc0Reads[APPS_2_INDEX]);
        BSE_UpdateData(adc0Reads[BSE_1_INDEX], adc0Reads[BSE_2_INDEX]);
        // ShockTravelUpdateData(
        //     adc0Reads[SUSP_TRAV_LINPOT1], adc0Reads[SUSP_TRAV_LINPOT2],
        //     adc0Reads[SUSP_TRAV_LINPOT3], adc0Reads[SUSP_TRAV_LINPOT4]);
    }
}
