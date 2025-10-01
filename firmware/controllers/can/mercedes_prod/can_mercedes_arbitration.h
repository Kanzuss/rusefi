#pragma once
#include "pch.h"

namespace MercedesArbitration {

// ===================== Mapping ESP/EGS/KOMBI (ton can_data.txt) =====================
static constexpr uint32_t ID_ESP_300   = 0x300;
static constexpr uint32_t ID_EGS_218   = 0x218;  // Tu décodes déjà
static constexpr uint32_t ID_GS_418    = 0x418;  // Tu décodes déjà  
static constexpr uint32_t ID_KOMBI_412 = 0x412;  // VSS

static constexpr uint16_t ESP_M_ESP_BIT   = 35;
static constexpr uint8_t  ESP_M_ESP_LEN   = 13;
static constexpr uint16_t EGS_M_EGS_BIT   = 3;
static constexpr uint8_t  EGS_M_EGS_LEN   = 13;
static constexpr uint16_t GS_SCHALT_BIT   = 26;
static constexpr uint16_t KOMBI_V_ANZ_BIT = 12;
static constexpr uint8_t  KOMBI_V_ANZ_LEN = 12;
static constexpr uint16_t GS_WHST_BIT     = 50;   // PRNDL dans 0x418
static constexpr uint8_t  GS_WHST_LEN     = 3;

// ===================== Configuration sécurité =====================
struct SafetyConfig {
    // Timeouts (ms) → fail-safe si données stale
    uint16_t espTimeoutMs   = 200;
    uint16_t egsTimeoutMs   = 200; 
    uint16_t gsTimeoutMs    = 200;
    uint16_t kombiTimeoutMs = 500;

    // Facteurs de clamp & lissage
    float minArbFactor   = 0.40f;  // Ne jamais descendre en dessous
    float smoothingAlpha = 0.30f;  // Lissage EMA (0..1)
    float unclampRate    = 0.05f;  // Vitesse remontée après shift

    // Conditions d'armement
    uint16_t armMinRpm   = 1200;
    float    armMinTps   = 0.10f;

    // Réduction pendant shift
    uint8_t reductionPctOnShift = 25;
};

// ===================== État exposé =====================
struct State {
    // Bruts normalisés (13 bits → 0..1)
    float espTorqueLimit = 1.0f;
    float egsTorqueReq   = 1.0f;

    // Arbitrage final (min*clampShift), lissé & borné
    float torqueArbFactor = 1.0f;

    // Shift & VSS
    bool  shiftActive = false;
    float vehicleSpeedKph = 0.0f;

    // Timestamps pour timeouts
    uint32_t lastEspTs = 0, lastEgsTs = 0, lastGsTs = 0, lastKombiTs = 0;

    // Statistiques debug
    uint32_t malformedDrop = 0;

    // AJOUT: PRNDL
    char  prndl = '?';
    
    // AJOUT: Statut transmission
    bool transmissionValid = false;
};

// ===================== API =====================
void init();
void setSafety(const SafetyConfig& config);

// Traitement frame (appelé depuis le hook RX)
void updateFromFrame(const CANRxFrame& frame);

// Getters
const State& getState();
float getTorqueLimitFactor();

// Intégration avec ton EngineState existant
void populateEngineState();

} // namespace MercedesArbitration