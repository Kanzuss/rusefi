#pragma once
#include "pch.h"
#include "periodic_thread_controller.h"

namespace MercedesTelemetry {

// ===================== Configuration télémétrie =====================
struct TelemetryConfig {
    bool enabled = true;
    uint16_t telemetryId = 0x520;      // ID télémétrie custom
    uint16_t broadcastRateHz = 20;     // 20Hz par défaut
    uint8_t targetBus = 1;             // CAN2 par défaut (bus rusEFI)
    
    // Scaling optionnel
    float rpmScale = 1.0f;
    float speedScale = 1.0f;
    float torqueScale = 100.0f;        // 0..1 → 0..100%
};

// ===================== Structure trame 0x520 =====================
#pragma pack(push, 1)
struct TelemetryFrame {
    uint16_t rpm;              // Moteur RPM
    uint8_t torqueFactor;      // Facteur arbitrage couple (0-100%)
    uint8_t shiftStatus;       // Bit 0: shift actif, Bit 1-7: réservé
    uint8_t prndl;             // Position levier (ASCII: 'P','R','N','D')
    uint8_t vehicleSpeed;      // Vitesse véhicule (km/h)
    uint8_t reserved1;
    uint8_t reserved2;
};
#pragma pack(pop)

// ===================== API =====================
void init();
void setConfig(const TelemetryConfig& config);

// Mise à jour des données (appelé depuis l'arbitrage)
void updateData(float torqueArbFactor, bool shiftActive, char prndl, float vehicleSpeedKph);

// Getter état actuel
const TelemetryConfig& getConfig();

} // namespace MercedesTelemetry