// shift_torque_reduction_controller.cpp

// Created by Kanzus on 9/27/25.
#include "pch.h"
#include <algorithm>
#include "controllers/can/mercedes_prod/can_mercedes_prod.h"

#if EFI_LAUNCH_CONTROL

#include "shift_torque_reduction_controller.h"
#include "engine_state.h"
#include "gppwm_channel_reader.h"
#include "system/efi_gpio.h"
#include "transmission_types.h"     // helpers nibble (GearPosition, mapping)
#if EFI_CAN_SUPPORT
#include "can_mercedes.h"
#endif

using std::max;

static inline const EngineState& ES() { return *getEngineState(); }

// Mappe nibble Mercedes -> index 0..8 (0 = non-roulant, 1..7 = D1..D7, 8 => 1 si jamais utilisé)
static inline int8_t gearIndexFromNibble(uint8_t raw) {
#if EFI_CAN_SUPPORT
    if (mercedesNibbleIsNonDriving(raw)) {
        return 0;
    }
    switch (mercedesNibbleToGearPosition(raw)) {
    case GearPosition::FIRST:   return 1;
    case GearPosition::SECOND:  return 2;
    case GearPosition::THIRD:   return 3;
    case GearPosition::FOURTH:  return 4;
    case GearPosition::FIFTH:   return 5;
    case GearPosition::SIXTH:   return 6;
    case GearPosition::SEVENTH: return 7;
    case GearPosition::EIGHTH:  return 8; // cas rare
    default: return 0;
    }
#else
    return 0;
#endif
}

void ShiftTorqueReductionController::update() {
    if (engineConfiguration->torqueReductionEnabled) {
        updateTriggerPinState();
        updateTimeConditionSatisfied();
        updateRpmConditionSatisfied();
        updateAppConditionSatisfied();

#if EFI_CAN_SUPPORT
        updateCanConditions();
#else
        isCanConditionSatisfied = true;
#endif
        isFlatShiftConditionSatisfied =
            torqueReductionTriggerPinState &&
            isTimeConditionSatisfied &&
            isRpmConditionSatisfied &&
            isAppConditionSatisfied &&
            isCanConditionSatisfied;

        // Sync UI/Lua
        state.isTorqueReductionTriggerPinValid = true;
        state.torqueReductionTriggerPinState   = torqueReductionTriggerPinState;
        state.isTimeConditionSatisfied         = isTimeConditionSatisfied;
        state.isRpmConditionSatisfied          = isRpmConditionSatisfied;
        state.isAppConditionSatisfied          = isAppConditionSatisfied;
        state.isFlatShiftConditionSatisfied    = isFlatShiftConditionSatisfied;
        state.isBelowTemperatureThreshold      = (Sensor::getOrZero(SensorType::Clt) < 120);
    }
}

// MODIFIER getSparkSkipRatio() pour être plus safe
float ShiftTorqueReductionController::getSparkSkipRatio() const {
    float result = 0.0f;
    auto x = readGppwmChannel(config->torqueReductionCutXaxis);
    const int8_t g = getCurrentGear();

    if (engineConfiguration->torqueReductionEnabled && isFlatShiftConditionSatisfied) {
        result = interpolate3d(
            config->torqueReductionIgnitionCutTable,
            config->torqueReductionCutGearBins, g,
            config->torqueReductionCutXBins, x.Value
        ) / 100.0f;
        
        // ✅ APPLIQUER l'arbitrage Mercedes avec vérification
#if EFI_CAN_SUPPORT
        result *= MercedesProd::getTorqueLimitFactor();
        
        // Optionnel: FORCER réduction pendant shift Mercedes
        const auto& arbState = MercedesProd::getArbitrationState();
        if (arbState.shiftActive) {
            result = std::max(result, 0.15f);
        }
#endif
    }
    return result;
}

void ShiftTorqueReductionController::updateTriggerPinState() {
    switch (engineConfiguration->torqueReductionActivationMode) {
    case TORQUE_REDUCTION_BUTTON:
        updateTriggerPinState(
            engineConfiguration->torqueReductionTriggerPin,
            engineConfiguration->torqueReductionTriggerPinMode,
            engine->engineState.lua.torqueReductionState
        );
        break;
    case LAUNCH_BUTTON:
        updateTriggerPinState(
            engineConfiguration->launchActivatePin,
            engineConfiguration->launchActivatePinMode,
            false
        );
        break;
    case TORQUE_REDUCTION_CLUTCH_DOWN_SWITCH:
        updateTriggerPinState(
            engineConfiguration->clutchDownPin,
            engineConfiguration->clutchDownPinMode,
            engine->engineState.lua.clutchDownState
        );
        break;
    case TORQUE_REDUCTION_CLUTCH_UP_SWITCH:
        updateTriggerPinState(
            engineConfiguration->clutchUpPin,
            engineConfiguration->clutchUpPinMode,
            engine->engineState.lua.clutchUpState
        );
        break;
#if EFI_CAN_SUPPORT
    case TORQUE_REDUCTION_CAN_SHIFT:
        updateCanTriggerState();
        break;
#endif
    default:
        break;
    }
}

// NOTE: paramètres non utilisés nommés en commentaire pour taire les warnings
void ShiftTorqueReductionController::updateTriggerPinState(
    const switch_input_pin_e /*pin*/,
    const pin_input_mode_e   /*mode*/,
    const bool               /*invalidPinState*/) {

    // Safety température : si pas encore actif, on empêche l’armement sous seuil
    if (!torqueReductionTriggerPinState) {
        isBelowTemperatureThreshold = false;
        if (engineConfiguration->torqueReductionActivationTemperature != 0) {
            const float clt = Sensor::getOrZero(SensorType::Clt);
            isBelowTemperatureThreshold =
                (clt < engineConfiguration->torqueReductionActivationTemperature);
            if (isBelowTemperatureThreshold) {
                return; // ignore pendant warmup
            }
        }
    }

#if !EFI_SIMULATOR
    // Implémentation simplifiée : considère la pin valide (sinon lis efiReadPin(pin, mode))
    isTorqueReductionTriggerPinValid = true;
    // torqueReductionTriggerPinState = efiReadPin(pin, mode);
#endif
}

void ShiftTorqueReductionController::updateTimeConditionSatisfied() {
    auto x = readGppwmChannel(config->torqueReductionTimeXaxis);
    const int8_t g = getCurrentGear();

    float t = interpolate3d(
        config->torqueReductionTimeTable,
        config->torqueReductionTimeGearBins, g,
        config->torqueReductionTimeXBins, x.Value
    );

#if EFI_CAN_SUPPORT
    if (engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CAN_SHIFT) {
        if ((ES().mercedesActualGear != ES().mercedesTargetGear) && t < 100.0f) {
            t = 100.0f;
        }
    }
#endif
    if (!torqueReductionTriggerPinState) {
        isTimeConditionSatisfied = false;
        return;
    }
    if (!engineConfiguration->limitTorqueReductionTime) {
        isTimeConditionSatisfied = true;
        return;
    }
    isTimeConditionSatisfied = (t > 0.0f) && !m_pinTriggeredTimer.hasElapsedMs(t);
}

void ShiftTorqueReductionController::updateRpmConditionSatisfied() {
    const float rpm = Sensor::getOrZero(SensorType::Rpm);

#if EFI_CAN_SUPPORT
    if (engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CAN_SHIFT) {
        const int8_t g = getCurrentGear();
        float arm = engineConfiguration->torqueReductionArmingRpm;

        if (g > 1 && g <= engineConfiguration->totalGearsCount) {
            arm *= (1.0f - ((g - 1) * 0.1f));
            arm  = std::max(arm, engineConfiguration->torqueReductionArmingRpm * 0.5f);
        }
        isRpmConditionSatisfied = (rpm >= arm);
        return;
    }
#endif

    isRpmConditionSatisfied = (rpm >= engineConfiguration->torqueReductionArmingRpm);
}

void ShiftTorqueReductionController::updateAppConditionSatisfied() {
    const auto app = Sensor::get(SensorType::DriverThrottleIntent);
    if (!app.Valid) { isAppConditionSatisfied = false; return; }

#if EFI_CAN_SUPPORT
    if (engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CAN_SHIFT) {
        const float canReq    = ES().mercedesTorqueRequest / 10.0f; // ajuste le scale selon ta spec
        const float effective = std::max(app.Value, canReq);
        isAppConditionSatisfied = (effective >= engineConfiguration->torqueReductionArmingApp);
        return;
    }
#endif

    isAppConditionSatisfied = (app.Value >= engineConfiguration->torqueReductionArmingApp);
}

void ShiftTorqueReductionController::init() {
    // no-op
}

#if EFI_CAN_SUPPORT
void ShiftTorqueReductionController::updateCanTriggerState() {
    if (!isMercedesTransmissionEnabled()) {
        torqueReductionTriggerPinState = false;
        return;
    }

    const bool prev     = torqueReductionTriggerPinState;
    const bool shifting = (ES().mercedesActualGear != ES().mercedesTargetGear);
    torqueReductionTriggerPinState = shifting;

    // Bloquer en N/P/R + conditions sécurité
    if (torqueReductionTriggerPinState) {
        if (mercedesNibbleIsNonDriving(ES().mercedesActualGear)) {
            torqueReductionTriggerPinState = false;
        }
        if (Sensor::getOrZero(SensorType::Rpm) < engineConfiguration->torqueReductionArmingRpm) {
            torqueReductionTriggerPinState = false;
        }
        if (ES().mercedesTransmissionTemp > 130) {
            torqueReductionTriggerPinState = false;
        }
    }

    // Kickdown = déclencheur si RPM > seuil
    if (ES().mercedesKickdownStatus && !torqueReductionTriggerPinState) {
        if (Sensor::getOrZero(SensorType::Rpm) > engineConfiguration->torqueReductionArmingRpm) {
            torqueReductionTriggerPinState = true;
        }
    }

    if (!prev && torqueReductionTriggerPinState) {
        m_pinTriggeredTimer.reset();
    }
}

void ShiftTorqueReductionController::updateCanConditions() {
    if (!isMercedesTransmissionEnabled()) {
        isCanConditionSatisfied = false;
        return;
    }

    const uint8_t raw = ES().mercedesActualGear;
    const bool transmissionValid = !mercedesNibbleIsNonDriving(raw) && (raw != 15 /*SNV*/);
    const bool shiftingActive    = (ES().mercedesActualGear != ES().mercedesTargetGear);
    const bool tempOk            = (ES().mercedesTransmissionTemp == 0) || (ES().mercedesTransmissionTemp <= 130);
    const bool converterOk       = true;

    isCanConditionSatisfied = transmissionValid && shiftingActive && tempOk && converterOk;
}
#endif // EFI_CAN_SUPPORT

int8_t ShiftTorqueReductionController::getCurrentGear() const {
#if EFI_CAN_SUPPORT
    if (isMercedesTransmissionEnabled()) {
        return gearIndexFromNibble(ES().mercedesActualGear);
    }
#endif
    // Fallback non-CAN
    return Sensor::getOrZero(SensorType::DetectedGear);
}

float ShiftTorqueReductionController::getTorqueReductionIgnitionRetard() const {
    auto  x = readGppwmChannel(config->torqueReductionIgnitionRetardXaxis);
    const int8_t g = getCurrentGear();

    float base = interpolate3d(
        config->torqueReductionIgnitionRetardTable,
        config->torqueReductionIgnitionRetardGearBins, g,
        config->torqueReductionIgnitionRetardXBins, x.Value
    );

#if EFI_CAN_SUPPORT
    if (engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CAN_SHIFT &&
        isMercedesTransmissionEnabled()) {

        if (ES().mercedesKickdownStatus)          base *= 1.3f;
        if (ES().mercedesTransmissionTemp > 120)   base *= 0.8f;
        if (ES().mercedesTransmissionMode == 1)    base *= 1.2f; // 1=SPORT ? adapter si autre mapping EWM
    }
#endif
    return base;
}

bool ShiftTorqueReductionController::isCanShiftActive() const {
#if EFI_CAN_SUPPORT
    return (engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CAN_SHIFT) &&
           isMercedesTransmissionEnabled() &&
            (ES().mercedesActualGear != ES().mercedesTargetGear);
#else
    return false;
#endif
}

ShiftTorqueReductionController::CanShiftStatus ShiftTorqueReductionController::getCanShiftStatus() const {
    CanShiftStatus s = {};
#if EFI_CAN_SUPPORT
    s.shiftInProgress       = (ES().mercedesActualGear != ES().mercedesTargetGear);
    s.currentGear           = gearIndexFromNibble(ES().mercedesActualGear);
    s.targetGear            = gearIndexFromNibble(ES().mercedesTargetGear);
    s.kickdownActive        = ES().mercedesKickdownStatus;
    s.fluidTemperature      = ES().mercedesTransmissionTemp;
    s.torqueConverterLocked = ES().mercedesTorqueConverterLocked;
    s.transmissionMode      = ES().mercedesTransmissionMode;
    s.transmissionEnabled   = isMercedesTransmissionEnabled();
#endif
    return s;
}

#endif // EFI_LAUNCH_CONTROL
