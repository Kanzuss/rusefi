#pragma once
#include "pch.h"

namespace MercedesBridge {

// ===================== Configuration MITM/Bridge =====================
struct MitmConfig {
    bool enabled = false;
    
    // Rôles bus
    uint8_t vehicleBus = 0;  // CAN1 = véhicule
    uint8_t rusEfiBus  = 1;  // CAN2 = rusEFI
    
    // Filtrage
    uint32_t passMask = 0, passVal = 0;    // Whitelist
    uint32_t blockMask = 0, blockVal = 0;  // Blacklist  
    uint32_t mapMask = 0, mapMatch = 0, mapReplace = 0; // Remap ID
    
    // Sécurité
    uint16_t rateLimitHz = 500;
    uint16_t antiEchoWindowMs = 20;
};

struct SnifferConfig {
    bool enabled = true;
    uint32_t rxMaskBus0 = 0, rxValBus0 = 0; // Filtres bus 0
    uint32_t rxMaskBus1 = 0, rxValBus1 = 0; // Filtres bus 1
};

// ===================== API =====================
void init();
void setConfig(const MitmConfig& mitm, const SnifferConfig& sniff);

// Hook RX principal
void processRxMessage(const size_t busIndex, const CANRxFrame& frame, efitick_t nowNt);

// Statistiques
struct Stats {
    uint32_t framesRelayed = 0;
    uint32_t duplicatesDropped = 0;
    uint32_t filteredOut = 0;
};
const Stats& getStats();

} // namespace MercedesBridge