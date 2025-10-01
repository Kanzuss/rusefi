#include "pch.h"

#if EFI_CAN_SUPPORT

#include "can_mercedes_arbitration.h"
#include "can_mercedes_config.h"
#include "can_mercedes_common.h"
#include "engine.h"
#include "sensor.h"
#include <cmath>

using namespace MercedesArbitration;

// ============ État local ============
namespace {
    static State g_state{};
}

// ============ Helpers bits Intel (LSB0) ============

static uint64_t readBitsIntel(const CANRxFrame& f, uint16_t startBit, uint8_t bitLen) {
    uint64_t acc = 0;
    for (uint8_t i = 0; i < bitLen; i++) {
        const uint16_t bit  = startBit + i;
        const uint8_t  byte = bit / 8U;
        const uint8_t  boff = bit % 8U;
        if (byte >= 8U) {
            break;
        }
        acc |= ((uint64_t)((f.data8[byte] >> boff) & 0x1U) << i);
    }
    return acc;
}

static inline bool readBool(const CANRxFrame& f, uint16_t bit) {
    return readBitsIntel(f, bit, 1U) != 0U;
}

static inline uint16_t clipU16(uint64_t v) {
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static inline float norm13(uint16_t v) {
    return (float)v / 8191.0f; // 13 bits
}

// ============ API ============

void MercedesArbitration::init() {
    g_state = State{};
    g_state.torqueArbFactor = 1.0f; // valeur sûre au boot
}

void MercedesArbitration::updateFromFrame(const CANRxFrame& frame) {
    const uint32_t id  = getCanId(frame);
    const systime_t now = chVTGetSystemTimeX();

    // Caches pour le calcul d’arbitrage
    static float esp        = 1.0f;
    static float egs        = 1.0f;
    static float shiftClamp = 1.0f;

    const auto& cfg = MercedesConfig::getArbitration();

    // ESP limitation (0x300)
    if (id == ID_ESP_300) {
        const uint16_t raw = clipU16(readBitsIntel(frame, ESP_M_ESP_BIT, ESP_M_ESP_LEN));
        if (raw <= 8191U) {
            esp = norm13(raw);
            g_state.espTorqueLimit = esp;
            g_state.lastEspTs = now;
        } else {
            g_state.malformedDrop++;
        }
    }

    // EGS demande/feedback (0x218)
    if (id == ID_EGS_218) {
        const uint16_t raw = clipU16(readBitsIntel(frame, EGS_M_EGS_BIT, EGS_M_EGS_LEN));
        if (raw <= 8191U) {
            egs = norm13(raw);
            g_state.egsTorqueReq = egs;
            g_state.lastEgsTs = now;
        } else {
            g_state.malformedDrop++;
        }
    }

    // Flag de shift (0x418) – hystérésis 2 échantillons
    static uint8_t shiftConsec = 0;
    if (id == ID_GS_418) {
        const bool schalt = readBool(frame, GS_SCHALT_BIT);
        g_state.lastGsTs = now;
        if (schalt) {
            if (shiftConsec < 2) { shiftConsec++; }
        } else {
            shiftConsec = 0;
        }
        g_state.shiftActive = (shiftConsec >= 2);
    }

    // PRNDL depuis 0x418
    if (id == ID_GS_418) {
        const uint8_t whst = (uint8_t)readBitsIntel(frame, GS_WHST_BIT, GS_WHST_LEN);
        switch (whst) {
            case 0: g_state.prndl = 'P'; break;
            case 1: g_state.prndl = 'R'; break;
            case 2:
            case 4: g_state.prndl = 'N'; break; // N up/down
            case 8: g_state.prndl = 'D'; break;
            default: g_state.prndl = '?'; break;
        }
        g_state.transmissionValid = (whst <= 8);
        g_state.lastGsTs = now;
    }

    // VSS via KOMBI (0x412)
    if (id == ID_KOMBI_412) {
        const uint16_t raw = (uint16_t)readBitsIntel(frame, KOMBI_V_ANZ_BIT, KOMBI_V_ANZ_LEN);
        // Hypothèse actuelle : 1 LSB = 1 kph (ajuster si nécessaire)
        g_state.vehicleSpeedKph = (float)raw;
        g_state.lastKombiTs = now;
    }

    // Timeouts -> neutralisation progressive
    auto expired =  -> bool {
        return ts == 0U || (chVTTimeElapsedSinceX(ts) > TIME_MS2I(toutMs));
    };

    const bool espExpired = expired(g_state.lastEspTs, cfg.espTimeoutMs);
    const bool egsExpired = expired(g_state.lastEgsTs, cfg.egsTimeoutMs);
    const bool gsExpired  = expired(g_state.lastGsTs,  cfg.gsTimeoutMs);

    if (espExpired) esp = 1.0f;
    if (egsExpired) egs = 1.0f;
    if (gsExpired) {
        shiftClamp = fminf(1.0f, shiftClamp + cfg.unclampRate);
        g_state.shiftActive = false;
    }

    // Clamp pendant shift
    if (g_state.shiftActive) {
        const float shiftCut = (100.0f - cfg.reductionPctOnShift) / 100.0f;
        shiftClamp = fminf(shiftClamp, shiftCut);
    } else {
        shiftClamp = fminf(1.0f, shiftClamp + cfg.unclampRate);
    }

    // Arbitrage base = min(ESP, EGS) * clamp_shift
    float arb = fminf(esp, egs) * shiftClamp;

    // Bornage sécurité + conditions d’armement
    arb = fmaxf(arb, cfg.minArbFactor);
    arb = fminf(arb, 1.0f);

    // 'engine' est un alias global vers ___engine -> jamais nul
    const float rpm   = engine->rpmCalculator.getRaw(); // API courante
    const float tps01 = getDriverTps01();               // 0..1
    const bool  armed = !((rpm < cfg.armMinRpm) || (tps01 < cfg.armMinTps));

    if (!armed) {
        arb = 1.0f; // pas de réduction si non armé
    }

    // Lissage EMA final
    const float a = fminf(1.0f, fmaxf(cfg.smoothingAlpha, 0.0f));
    g_state.torqueArbFactor = fminf(
        1.0f,
        g_state.torqueArbFactor * (1.0f - a) + a * arb
    );
}

const State& MercedesArbitration::getState() {
    return g_state;
}

float MercedesArbitration::getTorqueLimitFactor() {
    return g_state.torqueArbFactor;
}

void MercedesArbitration::populateEngineState() {
    // No-op (ajoute tes miroirs dans engine_state.h si tu veux exposer au live data)
}

#endif // EFI_CAN_SUPPORT