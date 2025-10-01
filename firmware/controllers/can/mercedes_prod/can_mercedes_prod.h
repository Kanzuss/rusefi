#pragma once
#include "pch.h"
#include "can_mercedes_arbitration.h"
#include "can_mercedes_bridge.h"
#include "can_mercedes_telemetry.h"
#include "engine.h"

namespace MercedesProd {

// ===================== API unifiée =====================
inline void init() {
    MercedesArbitration::init();
    MercedesBridge::init();
    MercedesTelemetry::init();
}

inline void setSafety(const MercedesArbitration::SafetyConfig& safety) {
    MercedesArbitration::setSafety(safety);
}

inline void setBridgeConfig(const MercedesBridge::MitmConfig& mitm, 
                           const MercedesBridge::SnifferConfig& sniff) {
    MercedesBridge::setConfig(mitm, sniff);
}

inline void setTelemetryConfig(const MercedesTelemetry::TelemetryConfig& telemetry) {
    MercedesTelemetry::setConfig(telemetry);
}

// Hook RX global - À APPELER depuis boardProcessCanRxMessage
inline void processRxMessage(const size_t busIndex, 
                           const CANRxFrame& frame, 
                           efitick_t nowNt) {
    // 1) Bridge & Sniffer (en premier)
    MercedesBridge::processRxMessage(busIndex, frame, nowNt);
    
    // 2) Arbitrage couple (ensuite)
    MercedesArbitration::updateFromFrame(frame);
    
    // 3) Mise à jour télémétrie avec les données d'arbitrage
    const auto& arbState = MercedesArbitration::getState();
    MercedesTelemetry::updateData(
        arbState.torqueArbFactor,
        arbState.shiftActive,
        arbState.prndl,
        arbState.vehicleSpeedKph
    );
    
    // 4) CORRECTION: Appel correct avec namespace
    MercedesArbitration::populateEngineState();
}

// CORRECTION: Supprimer la fonction populateEngineState() de MercedesProd
// et utiliser directement celle de MercedesArbitration

// Getters pour intégration
inline float getTorqueLimitFactor() {
    return MercedesArbitration::getTorqueLimitFactor();
}

inline const MercedesArbitration::State& getArbitrationState() {
    return MercedesArbitration::getState();
}

inline const MercedesBridge::Stats& getBridgeStats() {
    return MercedesBridge::getStats();
}

inline const MercedesTelemetry::TelemetryConfig& getTelemetryConfig() {
    return MercedesTelemetry::getConfig();
}

} // namespace MercedesProd