#include "pch.h"

#if EFI_CAN_SUPPORT

#include "can_mercedes_telemetry.h"
#include "can_mercedes_config.h"
#include "can_mercedes_common.h"
#include "can.h"
#include "hal.h"
#include "engine.h"
#include "sensor.h"

using namespace MercedesTelemetry;

// ============ État ============

namespace {
    static TelemetryFrame g_currentFrame{};
}

// ============ Helpers HAL ============

static inline CANDriver* drvForBus(size_t bus) {
    return (bus == 0) ? &CAND1 : &CAND2;
}

static inline void buildTx(CANTxFrame& tx, bool ext, uint32_t id, uint8_t dlc, const uint8_t* data) {
#if defined(STM32G4XX)
    tx.common.RTR = 0;
#else
    tx.RTR = CAN_RTR_DATA;
#endif
    tx.IDE = ext ? 1U : 0U;

#if defined(CAN_EID) && defined(CAN_SID)
    if (ext) { CAN_EID(tx) = id; } else { CAN_SID(tx) = id; }
#else
    if (ext) { tx.EID = id; } else { tx.SID = id; }
#endif

    tx.DLC = dlc;
    for (uint8_t i = 0; i < dlc && i < 8; i++) {
        tx.data8[i] = data[i];
    }
}

static inline bool sendFrame(size_t bus, const CANTxFrame& tx) {
#ifndef CAN_TIMEOUT
#   define CAN_TIMEOUT MS2NT(100)
#endif
    return canTransmitTimeout(drvForBus(bus), CAN_ANY_MAILBOX, &tx, CAN_TIMEOUT) == MSG_OK;
}

// ============ Contrôleur périodique ============

class MercedesTelemetryController : public PeriodicController<64> {
public:
    MercedesTelemetryController()
        : PeriodicController("MERC TELEM", PRIO_CAN_TX - 1, 20.0f) {} // 20 Hz par défaut

    void PeriodicTask(efitick_t) override {
        const auto& cfg = MercedesConfig::getTelemetry();
        if (!cfg.enabled || !engine) {
            return;
        }

        // Renseigner le champ rpm (scale TS)
        const float rpm = engine->rpmCalculator.getRpm();
        const uint16_t rpmScaled = (uint16_t)clampF(rpm * cfg.rpmScale, 0.0f, 65535.0f);
        g_currentFrame.rpm = rpmScaled;

        // Emit payload (8 octets)
        uint8_t data[8]{};
        static_assert(sizeof(TelemetryFrame) <= 8, "TelemetryFrame > 8 octets");
        memcpy(data, &g_currentFrame, sizeof(g_currentFrame));

        // ID étendu si > 11 bits
        const bool ext = (cfg.telemetryId > 0x7FFu);

        CANTxFrame tx{};
        buildTx(tx, ext, cfg.telemetryId, 8, data);
        (void)sendFrame(cfg.targetBus, tx);
    }
};

static MercedesTelemetryController g_telemetryController;

// ============ API ============

void MercedesTelemetry::init() {
    g_currentFrame = TelemetryFrame{};
    const auto& cfg = MercedesConfig::getTelemetry();
    // setPeriod prend une fréquence (Hz) dans PeriodicController
    g_telemetryController.setPeriod((float)cfg.broadcastRateHz);
    g_telemetryController.start();
}

void MercedesTelemetry::setConfig(const TelemetryConfig& telemetryConfig) {
    // Option : adapter uniquement la période selon la demande
    g_telemetryController.setPeriod((float)telemetryConfig.broadcastRateHz);
}

void MercedesTelemetry::updateData(float torqueArbFactor, bool shiftActive, char prndl, float vehicleSpeedKph) {
    const auto& cfg = MercedesConfig::getTelemetry();
    if (!cfg.enabled) {
        return;
    }

    g_currentFrame.torqueFactor = (uint8_t)clampF(torqueArbFactor * cfg.torqueScale, 0.0f, 255.0f);
    g_currentFrame.shiftStatus  = shiftActive ? 0x01u : 0x00u;
    g_currentFrame.prndl        = (uint8_t)prndl;
    g_currentFrame.vehicleSpeed = (uint8_t)clampF(vehicleSpeedKph * cfg.speedScale, 0.0f, 255.0f);
}

const TelemetryConfig& MercedesTelemetry::getConfig() {
    return MercedesConfig::getTelemetry();
}

