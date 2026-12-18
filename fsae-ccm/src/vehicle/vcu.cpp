// Anteater Electric Racing, 2025

#define SPEED_CONTROL_ENABLED 0
#define SPEED_P_GAIN 0.01F // Proportional gain for speed control
#define SPEED_I_GAIN 0.1F  // Integral gain for speed control
#define LOW_VOLT_LIMIT 2.3F
#define BMS_TIMEOUT_TICKS pdMS_TO_TICKS(500) // PLACEHOLDER

constexpr float TEMP_START = 70.0f; // Temperature at which Derating Starts
constexpr float TEMP_MAX = 100.0f;  // Max Temperature, any Temperature greater
                                    // than this returns max derating factor


#include "vehicle/vcu.h"
#include "devices/linpots.h"
#include "peripherals/can.h"
#include "peripherals/gpio.h"
#include "peripherals/wdt.h"
#include "vehicle/controls/regen.h"

#include "utils/utils.h"

#include "vehicle/comms/bus.h"
#include "vehicle/comms/pcc.h"
#include "vehicle/comms/telemetry.h"
#include "vehicle/devices/apps.h"
#include "vehicle/devices/bse.h"
#include "vehicle/devices/dti.h"
#include "vehicle/devices/rtm.h"
#include "vehicle/devices/speaker.h"
#include "vehicle/devices/wss.h"
#include "vehicle/faults.h"
#include "vehicle/vcu.h"
#include <arduino_freertos.h>

// template <typename T> T constrain(T val, T minVal, T maxVal) {
//     if (val < minVal)
//         return minVal;
//     if (val > maxVal)
//         return maxVal;
//     return val;
// }

static VehicleState vehicleState;
static DriveState driveState;
static TickType_t xLastWakeTime;

// Fill in approved values here; zero defaults disable the calculation.
static const RegenConfig regenConfig{};
// Debugger observations only. These values never reach a DTI command.
static volatile float regenPreviewMotorA = 0.0f;
static volatile float regenPreviewBatteryA = 0.0f;
bool hornEnable = false;
static float debugPedalDemand = 0.0f;

// Define 3 Presets (Steepness k, Midpoint x0)
// Map 0: Rain (High precision, late power)
// Map 1: Endurance (Balanced, predictable)
// Map 2: Autocross  (More linear + induce level shift)

const float k_vals[] PROGMEM = {10.0f, 9.0f, 12.0f};
const float x0_vals[] PROGMEM = {0.7f, 0.425f, 0.375f};

static float k = 0.0f, x0 = 0.0f, low_limit = 0.0f, high_limit = 0.0f;

void VCU_Init() {
    vehicleState = STATE_PRECHARGING; // DEFAULT TO PRECHARGE
    regenPreviewMotorA = 0.0f;
    regenPreviewBatteryA = 0.0f;

    driveState.controlMode = TORQUE;
    driveState.driveStrategy = OPEN_LOOP;
    DTI_LinkControlMode(&driveState.controlMode);
    pinMode(28, 1);
    digitalWrite(28, 1);

    k = k_vals[ACTIVE_MAP];
    x0 = x0_vals[ACTIVE_MAP];

    low_limit = 1.0f / (1.0f + expf(-k * (0.0f - x0)));
    high_limit = 1.0f / (1.0f + expf(-k * (1.0f - x0)));
}

void threadVCU(void *pvParameters) {
    while (true) {
        vcu_last_run_tick = xTaskGetTickCount(); // update WDT tick
        float pedalAccel = APPS_GetAPPSReading();
        float targetTorque = 0.0f;
        Faults_HandleFaults();
        WSS_Update();
        // Serial.println(vehicleState);

#if HIMAC_FLAG
        pedalAccel = debugPedalDemand;
#endif 
        //add freshness check for the bms data

        // Preview only: existing getters do not establish telemetry freshness.
        RegenInputs regenInputs;
        taskENTER_CRITICAL();
        regenInputs.accelerator = pedalAccel;
        regenInputs.brakePsi = BSE_VOLTAGE_TO_PSI(BSE_GetBSEAverage());
        regenInputs.brakeRestPsi = (BSE_MIN_PSI1 + BSE_MIN_PSI2) / 2.0f;
        const OrionBMSData *battery = BMS_GetOrionData();
        regenInputs.packV = battery->packVoltage;
        regenInputs.batteryLowC = battery->lowTemp;
        regenInputs.batteryHighC = battery->highTemp;
        regenInputs.chargeLimitA = battery->chargeLimit;
        // add soc: 
        regenInputs.soc = battery->soc; 
        regenInputs.forwardErpm = DTI_GetDTIData()->eRPM;
        const bool inverterHealthy = DTI_GetDTIData()->faultCode == 0;
        const TickType_t now = xTaskGetTickCount();
        const bool bmsDataFresh = battery->hasReceivedOBMS1 && battery->hasReceivedOBMS2 && 
                                 (now - battery->lastRxTickOBMS1) < BMS_TIMEOUT_TICKS && 
                                 (now- battery->lastRxTickOBMS2) < BMS_TIMEOUT_TICKS; 
        taskEXIT_CRITICAL();
        RegenRequest preview;
        if (vehicleState == STATE_DRIVING && RTM_ButtonState() &&
            Faults_CheckAllClear() && inverterHealthy && !HIMAC_FLAG &&
            bmsDataFresh) {
            preview = Regen_Calculate(regenInputs, regenConfig);
        }
        regenPreviewMotorA = preview.motorBrakeA;
        regenPreviewBatteryA = preview.batteryChargeLimitA;

        switch (vehicleState) {
        case STATE_PRECHARGING: /* default state */
            vehicleState = STATE_IDLE;
            DTI_SendEnableCommand(false);

            // ENSURE never above 80kW limit (in DTI asw)
            DTI_SetDCLimits(300.0F, -2.0);
            DTI_SetACLimits(400.0F, -AC_MAX_R);
            if (PCC_PrechargeComplete()) {
                vehicleState = STATE_IDLE;
            }
            break;
        case STATE_IDLE:
            // Serial.println("state idle\n");
            //   transition to IDLE
            if (BSE_BrakesPressed()) {
                //     if(RTM_ButtonState()) {
                //         Serial.print("active | ");
                //     } else {
                //         Serial.print("inactive | ");
                //     }
                //     Serial.print("Fault Status: ");
                // if(Faults_CheckAllClear()){
                //     Serial.print("Faults: ");
                //     Serial.println(Faults_GetFaults());
                // } else {
                //     Serial.println("Clear");
                // }
                if (RTM_ButtonState() && (Faults_GetFaults() == 0)) {
                    // assume rtm button gets sent, stays 1
                    if (hornEnable) {
                        // Serial.println("Playing Audio");
                        digitalWrite(28, 1);
                        delay(1000);
                        digitalWrite(28, 0);
                        if (PCC_PrechargeComplete()) {
                            // Serial.println("This is getting triggered!");
                            vehicleState = STATE_DRIVING;
                        }
                        hornEnable = false;
                    }
                    // Speaker_Play(); // Play Ready to Drive sound obsolete
                    // after switching to horn
                }
            } else {
                digitalWrite(28, 0);
                hornEnable = true;
                RTM_ButtonReset();
                DTI_SendEnableCommand(false);
            }
            // motorData.desiredTorque = 0.0F;

            break;
        case STATE_DRIVING: {
            // if (!HIMAC_FLAG || RTM_ButtonState() == false) {
            //     vehicleState = STATE_IDLE;
            // } else {
            if (RTM_ButtonState()) {

                DTI_SendEnableCommand(true);
                if (HIMAC_FLAG) {
                    targetTorque = VCU_TorqueMap(debugPedalDemand);
                } else {
                    targetTorque = VCU_TorqueMap(pedalAccel);
                }

                // float batteryFactor =
                // VCU_Derate(BMS_GetOrionData()->highTemp); float
                // motorFactor = VCU_Derate(DTI_GetDTIData()->motorTemp);
                // float inverterFactor =
                // VCU_Derate(DTI_GetDTIData()->controllerTemp);

                // // Get the Smallest Factor
                // float smallestFactor =
                //     min(batteryFactor, min(motorFactor, inverterFactor));

                DTI_SetDCLimits(350.0F, -preview.batteryChargeLimitA);
                DTI_SetACLimits(400.0F, -AC_MAX_R);

                DTI_SendAccelCommand(targetTorque);

                // Regen preview is not connected to the inverter yet.

            } else {
                vehicleState = STATE_IDLE;
                targetTorque = 0;
            }

        } break;

        case STATE_FAULT:
            // DTI_SendEnableCommand(false);
            if (Faults_CheckAllClear()) {
                VCU_ClearFaultState();
            }
            break;
        default:
            break;
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

// float VCU_Derate(float temperature) {
//     float factor = 1.0f;
//     float min_factor = 0.2f;
//     temperature = constrain(temperature, TEMP_START, TEMP_MAX);
//     // Piecewise Linear Derating
//     factor = 1.0f - (1.0f - min_factor) *
//                         ((temperature - TEMP_START) / (TEMP_MAX -
//                         TEMP_START));
//     return factor;
// }

// TODO switch to LUT for all applicable strategies
float VCU_TorqueMap(float pedal) {

    float target = 0.0f;
    switch (driveState.driveStrategy) {
    case OPEN_LOOP:
        // Raw Sigmoid curve
        {
            float raw = 1.0f / (1.0f + expf(-k * (pedal - x0)));
            float normalized_ratio =
                (raw - low_limit) / (high_limit - low_limit);
            normalized_ratio = CLAMP(normalized_ratio, 0.0f, 1.0f);
            target = CLAMP((normalized_ratio * 100), 0, 100);

            break;
        }
    case TRACTION_CTRL: {
        /* TC implementation */
    } break;
    case LAUNCH_CTRL: {
        /* LC implemnetation */
    } break;
    default: {
        break;
    }
    }
    return CLAMP(target, 0.0f, 100.0f);
}
void VCU_SetFaultState() { vehicleState = STATE_IDLE; }

void VCU_SetState(VehicleState state) { vehicleState = state; }

void VCU_ForceFaultIdleState() { RTM_ButtonReset(); }

void VCU_ClearFaultState() { vehicleState = STATE_DRIVING; }

// void VCU_SetDebugPedalDemand(float pedalDemand) {
//     debugPedalDemand = constrain(pedalDemand, 0.0f, 1.0f);
// }

VehicleState VCU_GetState() { return vehicleState; }
