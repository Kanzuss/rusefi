// transmission_controller.cpp (PATCH)
#include "pch.h"
#include "transmission_controller.h"
#include "engine.h"
#include "engine_state.h"
#include "sensor.h"
#include "transmission_types.h" // mapping nibble <-> GearPosition
#if EFI_CAN_SUPPORT
 #include "can_mercedes.h"
#endif

#if EFI_TCU

static inline const EngineState& ES() { return *getEngineState(); }

TransmissionController::TransmissionController() {}

void TransmissionController::update() {
    if (!isTransmissionControllerEnabled()) return;
    updateTransmissionTemperature();
    updateTorqueConverterLockup();
    updateShiftLogic();
    updateKickdownDetection();
    updateMercedesIntegration();
}

void TransmissionController::updateTransmissionTemperature() {
#if EFI_CAN_SUPPORT
    const uint8_t canTemp = ES().mercedesTransmissionTemp;
#else
    const uint8_t canTemp = 0;
#endif
    if (canTemp > 0) {
        transmissionState.fluidTemperature = canTemp;
        return;
    }
    // Fallback simple basé sur charge/rpm
    const float loadFactor = engine->engineState.tps / 100.0f;
    const float rpmFactor  = engine->rpmCalculator.getRaw() / 6000.0f;
    transmissionState.fluidTemperature = (uint8_t)(80 + (loadFactor * rpmFactor * 20));
}

void TransmissionController::updateTorqueConverterLockup() {
    if (!isAutomaticTransmission()) {
        transmissionState.torqueConverterLocked = false;
        return;
    }
    const bool shouldLock =
        (engine->rpmCalculator.getRaw() > 2000) &&
        (engine->engineState.tps > 10) &&
        (numericGearFromEngineState() >= torqueConverterLockupGear);

    transmissionState.torqueConverterLocked = shouldLock;

#if EFI_CAN_SUPPORT
    // Réplique l’info vers l’état Mercedes si pas de TCU CAN actif
    if (!isMercedesCanEnabled()) {
        getEngineState()->mercedesTorqueConverterLocked = shouldLock;
    }
#endif
}

void TransmissionController::updateShiftLogic() {
    if (!isAutomaticTransmission()) {
        return;
    }

    const uint16_t rpm = (uint16_t)engine->rpmCalculator.getRaw();
    const uint8_t currentGearNum = numericGearFromEngineState(); // 0 si N/P/R/unknown
    if (currentGearNum == 0) {
        return; // pas de shift en N/P/R (ou unknown)
    }

    // 722.6 = 5 rapports => valeur par défaut conservatrice
    constexpr uint8_t kDefaultMaxGear = 5;
    const uint16_t upTh   = (upshiftRpm  > 0) ? upshiftRpm  : 3000;
    const uint16_t downTh = (downshiftRpm > 0) ? downshiftRpm : (uint16_t)(upTh * 0.6f);

    GearPosition newTarget = transmissionState.targetGear;
    if (rpm > upTh && currentGearNum < kDefaultMaxGear) {
        newTarget = static_cast<GearPosition>(clampGear(currentGearNum + 1, 1, kDefaultMaxGear));
    } else if (rpm < downTh && currentGearNum > 1) {
        newTarget = static_cast<GearPosition>(clampGear(currentGearNum - 1, 1, kDefaultMaxGear));
    } else {
        return;
    }

    executeShift(newTarget);

#if EFI_CAN_SUPPORT
    if (!isMercedesCanEnabled()) {
        getEngineState()->mercedesTargetGear = static_cast<uint8_t>(newTarget);
    }
#endif
}

void TransmissionController::updateKickdownDetection() {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled() && ES().mercedesKickdownStatus) {
        transmissionState.kickdownActive = true;
        return;
    }
#endif
    const float throttleDelta = engine->engineState.tps - engine->engineState.lastTps;
    transmissionState.kickdownActive = (throttleDelta > 25.0f);
}

void TransmissionController::updateMercedesIntegration() {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        const uint8_t ag = ES().mercedesActualGear;
        const uint8_t tg = ES().mercedesTargetGear;
        transmissionState.currentGear           = mercedesNibbleToGearPosition(ag);
        transmissionState.targetGear            = mercedesNibbleToGearPosition(tg);
        transmissionState.currentMode           = static_cast<TransmissionMode>(ES().mercedesTransmissionMode);
        transmissionState.torqueConverterLocked = ES().mercedesTorqueConverterLocked;
        if (ES().mercedesTransmissionTemp > 0) {
            transmissionState.fluidTemperature  = ES().mercedesTransmissionTemp;
        }
        transmissionState.transmissionInputRpm  = ES().mercedesTransmissionInputRpm;
        transmissionState.transmissionOutputRpm = ES().mercedesTransmissionOutputRpm;
        transmissionState.shiftInProgress       = (ag != tg);
    }
#endif
}

// Helpers ---------------------------------------------------------------------
bool TransmissionController::shouldUpshift() const {
    const uint16_t rpm = (uint16_t)engine->rpmCalculator.getRaw();
    const uint16_t upTh = (upshiftRpm > 0) ? upshiftRpm : 3000;
    const uint8_t  g    = const_cast<TransmissionController*>(this)->numericGearFromEngineState();
    constexpr uint8_t kDefaultMaxGear = 5;
    return isAutomaticTransmission() && (rpm > upTh) && (g > 0) && (g < kDefaultMaxGear);
}

bool TransmissionController::shouldDownshift() const {
    const uint16_t rpm   = (uint16_t)engine->rpmCalculator.getRaw();
    const uint16_t upTh  = (upshiftRpm > 0) ? upshiftRpm : 3000;
    const uint16_t downTh= (downshiftRpm > 0) ? downshiftRpm : (uint16_t)(upTh * 0.6f);
    const uint8_t  g     = const_cast<TransmissionController*>(this)->numericGearFromEngineState();
    return isAutomaticTransmission() && (rpm < downTh) && (g > 1);
}

void TransmissionController::executeShift(GearPosition target) {
    transmissionState.targetGear = target;
    transmissionState.shiftInProgress = true;
    shiftStartTime = getTimeNowNt();
}

// Mappe nibble Mercedes -> index 0..8 (0 si non roulant)
uint8_t TransmissionController::numericGearFromEngineState() {
#if EFI_CAN_SUPPORT
    const uint8_t raw = ES().mercedesActualGear;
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
        case GearPosition::EIGHTH:  return 8;
        default: return 0;
    }
#else
    return 0;
#endif
}

uint8_t TransmissionController::clampGear(uint8_t g, uint8_t minG, uint8_t maxG) {
    if (g < minG) return minG;
    if (g > maxG) return maxG;
    return g;
}

// API publique ----------------------------------------------------------------
void TransmissionController::setGear(GearPosition gear) {
    executeShift(gear);
#if EFI_CAN_SUPPORT
    if (!isMercedesCanEnabled()) {
        getEngineState()->mercedesTargetGear = static_cast<uint8_t>(gear);
    }
#endif
}

void TransmissionController::setMode(TransmissionMode mode) {
    transmissionState.currentMode = mode;
#if EFI_CAN_SUPPORT
    if (!isMercedesCanEnabled()) {
        getEngineState()->mercedesTransmissionMode = static_cast<uint8_t>(mode);
    }
#endif
}

void TransmissionController::enableKickdown(bool enable) {
#if EFI_CAN_SUPPORT
    if (!isMercedesCanEnabled()) {
        getEngineState()->mercedesKickdownStatus = enable;
    } else {
        (void)enable; // TCU OEM maître
    }
#else
    (void)enable;
#endif
}

GearPosition TransmissionController::getCurrentGear() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return mercedesNibbleToGearPosition(ES().mercedesActualGear);
    }
#endif
    return transmissionState.currentGear;
}

GearPosition TransmissionController::getTargetGear() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return mercedesNibbleToGearPosition(ES().mercedesTargetGear);
    }
#endif
    return transmissionState.targetGear;
}

TransmissionMode TransmissionController::getCurrentMode() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return static_cast<TransmissionMode>(ES().mercedesTransmissionMode);
    }
#endif
    return transmissionState.currentMode;
}

uint8_t TransmissionController::getFluidTemperature() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled() && ES().mercedesTransmissionTemp > 0) {
        return ES().mercedesTransmissionTemp;
    }
#endif
    return transmissionState.fluidTemperature;
}

bool TransmissionController::isTorqueConverterLocked() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return ES().mercedesTorqueConverterLocked;
    }
#endif
    return transmissionState.torqueConverterLocked;
}

bool TransmissionController::isKickdownActive() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return ES().mercedesKickdownStatus;
    }
#endif
    return transmissionState.kickdownActive;
}

bool TransmissionController::isShiftInProgress() const {
#if EFI_CAN_SUPPORT
    if (isMercedesCanEnabled()) {
        return ES().mercedesActualGear != ES().mercedesTargetGear;
    }
#endif
    return transmissionState.shiftInProgress;
}

// Globals/Utils ----------------------------------------------------------------
static TransmissionController g_tcu;
TransmissionController* getTransmissionController() { return &g_tcu; }
void initTransmissionController() {/* no-op */}

// Activé si on compile EFI_TCU ou si l’intégration CAN Mercedes est active
bool isTransmissionControllerEnabled() {
#if EFI_TCU
    return true;
#else
    return isMercedesCanEnabled();
#endif
}

bool isAutomaticTransmission() { return isTransmissionControllerEnabled(); }
bool isManualTransmission()    { return !isAutomaticTransmission(); }

#endif // EFI_TCU