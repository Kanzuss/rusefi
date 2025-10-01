#pragma once
#include "pch.h"
#include "engine_configuration.h"

namespace MercedesConfig {

// Getters pour accéder à la configuration depuis les modules
inline const can_mercedes_arbitration_s& getArbitration() {
    return engineConfiguration->canMercedes.arbitration;
}

inline const can_mercedes_bridge_s& getBridge() {
    return engineConfiguration->canMercedes.bridge;
}

inline const can_mercedes_telemetry_s& getTelemetry() {
    return engineConfiguration->canMercedes.telemetry;
}

// Setters pour initialisation (optionnel)
inline void setDefaults() {
    can_mercedes_s* config = &engineConfiguration->canMercedes;
    
    // Arbitration defaults
    config->arbitration.espTimeoutMs = 200;
    config->arbitration.egsTimeoutMs = 200;
    config->arbitration.gsTimeoutMs = 200;
    config->arbitration.kombiTimeoutMs = 500;
    config->arbitration.minArbFactor = 0.40f;
    config->arbitration.smoothingAlpha = 0.30f;
    config->arbitration.unclampRate = 0.05f;
    config->arbitration.armMinRpm = 1200;
    config->arbitration.armMinTps = 0.10f;
    config->arbitration.reductionPctOnShift = 25;
    
    // Bridge defaults
    config->bridge.enabled = false;
    config->bridge.vehicleBus = 0;
    config->bridge.rusEfiBus = 1;
    config->bridge.rateLimitHz = 500;
    config->bridge.antiEchoWindowMs = 20;
    config->bridge.passMask = 0;
    config->bridge.passVal = 0;
    config->bridge.blockMask = 0;
    config->bridge.blockVal = 0;
    config->bridge.mapMask = 0;
    config->bridge.mapMatch = 0;
    config->bridge.mapReplace = 0;
    config->bridge.snifferEnabled = true;
    config->bridge.sniffRxMaskBus0 = 0;
    config->bridge.sniffRxValBus0 = 0;
    config->bridge.sniffRxMaskBus1 = 0;
    config->bridge.sniffRxValBus1 = 0;
    
    // Telemetry defaults
    config->telemetry.enabled = true;
    config->telemetry.telemetryId = 0x520;
    config->telemetry.broadcastRateHz = 20;
    config->telemetry.targetBus = 1;
    config->telemetry.rpmScale = 1.0f;
    config->telemetry.speedScale = 1.0f;
    config->telemetry.torqueScale = 100.0f;
}

} // namespace MercedesConfig