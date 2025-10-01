#include "pch.h"

#if EFI_CAN_SUPPORT

#include "can_mercedes_bridge.h"
#include "can_mercedes_config.h"
#include "can_mercedes_common.h"
#include "can.h"
#include "hal.h"

using namespace MercedesBridge;

// ============ State & Stats ============
namespace {
    static Stats g_stats{};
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

// Si CAN_ISX n’est pas fourni par le HAL, fallback sur le flag IDE
#ifndef CAN_ISX
#   define CAN_ISX(f) ((f).IDE != 0)
#endif

// ============ Anti-echo ============

struct RecentFrame {
    uint32_t id; uint8_t dlc; uint8_t fromBus;
    uint8_t data[8]; efitick_t t;
};

static constexpr int kRecentMax = 64;
static RecentFrame g_recent[kRecentMax];
static int g_recentIdx = 0;

static bool isDuplicate(const CANRxFrame& f, size_t bus, efitick_t nowNt, int antiEchoWindowMs) {
    const uint32_t id = getCanId(f);
    const efitick_t window = MS2NT((uint32_t)antiEchoWindowMs);

    for (int i = 0; i < kRecentMax; i++) {
        const auto& r = g_recent[i];
        if (r.id == id && r.dlc == f.DLC && r.fromBus != bus && (nowNt - r.t) < window) {
            bool same = true;
            for (int b = 0; b < f.DLC; b++) {
                if (r.data[b] != f.data8[b]) { same = false; break; }
            }
            if (same) return true;
        }
    }
    return false;
}

static void stashRecent(const CANRxFrame& f, size_t bus, efitick_t nowNt) {
    auto& r = g_recent[g_recentIdx++ & (kRecentMax - 1)];
    r.id = getCanId(f);
    r.dlc = f.DLC;
    r.fromBus = (uint8_t)bus;
    r.t = nowNt;
    for (int b = 0; b < f.DLC; b++) r.data[b] = f.data8[b];
}

// ============ Filtrage / Remap ============

static inline bool passWL(uint32_t id, uint32_t mask, uint32_t val) {
    return (mask == 0U) || ((id & mask) == val);
}

static inline bool hitBL(uint32_t id, uint32_t mask, uint32_t val) {
    return (mask != 0U) && ((id & mask) == val);
}

static inline void maybeRemap(uint32_t& id, const MitmConfig& c) {
    if ((id & c.mapMask) == c.mapMatch) {
        id = c.mapReplace;
    }
}

// Whitelist par défaut (IDs Mercedes connus)
static bool isIdAllowedDefault(uint32_t id) {
    return id == 0x300 || id == 0x218 || id == 0x418 || id == 0x412;
}

// ============ Relay MITM ============

static void relayFrame(size_t inBus, const CANRxFrame& f, efitick_t nowNt, const MitmConfig& cfg) {
    if (!cfg.enabled) return;

    // Flux autorisé ?
    if (inBus != cfg.vehicleBus && inBus != cfg.rusEfiBus)
        return;

    const uint32_t id = getCanId(f);

    // Whitelist stricte par défaut si passMask==0
    if (!isIdAllowedDefault(id) && cfg.passMask == 0U) {
        g_stats.filteredOut++;
        return;
    }

    // Filtrage custom
    if (!passWL(id, cfg.passMask, cfg.passVal)) {
        g_stats.filteredOut++;
        return;
    }

    if (hitBL(id, cfg.blockMask, cfg.blockVal)) {
        g_stats.filteredOut++;
        return;
    }

    // Anti-echo
    if (isDuplicate(f, inBus, nowNt, (int)cfg.antiEchoWindowMs)) {
        g_stats.duplicatesDropped++;
        return;
    }

    // Détermination bus sortant
    const size_t outBus = (inBus == cfg.vehicleBus) ? cfg.rusEfiBus : cfg.vehicleBus;

    // Remap optionnel
    uint32_t outId = id;
    maybeRemap(outId, cfg);

    // Construction et envoi
    CANTxFrame tx{};
    const bool ext = CAN_ISX(f);
    buildTx(tx, ext, outId, f.DLC, f.data8);

    if (sendFrame(outBus, tx)) {
        stashRecent(f, inBus, nowNt);
        g_stats.framesRelayed++;
    }
}

// ============ Sniffer ============

static void sniffFrame(size_t bus, const CANRxFrame& f, const SnifferConfig& cfg) {
    if (!cfg.snifferEnabled) return;

    const uint32_t id = getCanId(f);
    bool show = false;

    if (bus == 0) {
        show = (cfg.sniffRxMaskBus0 == 0U) || ((id & cfg.sniffRxMaskBus0) == cfg.sniffRxValBus0);
    } else {
        show = (cfg.sniffRxMaskBus1 == 0U) || ((id & cfg.sniffRxMaskBus1) == cfg.sniffRxValBus1);
    }

    if (!show) return;

    if (CAN_ISX(f)) {
        efiPrintf("CAN%u RX: ID %07lx DLC %d: %02x %02x %02x %02x %02x %02x %02x %02x",
                  (unsigned)bus, (unsigned long)id, f.DLC,
                  f.data8[0], f.data8[1], f.data8[2], f.data8[3],
                  f.data8[4], f.data8[5], f.data8[6], f.data8[7]);
    } else {
        efiPrintf("CAN%u RX: ID %03lx DLC %d: %02x %02x %02x %02x %02x %02x %02x %02x",
                  (unsigned)bus, (unsigned long)id, f.DLC,
                  f.data8[0], f.data8[1], f.data8[2], f.data8[3],
                  f.data8[4], f.data8[5], f.data8[6], f.data8[7]);
    }
}

// ============ API ============

void MercedesBridge::init() {
    g_stats = Stats{};
}

void MercedesBridge::setConfig(const MitmConfig&, const SnifferConfig&) {
    // No-op: on s’appuie sur la conf TunerStudio via MercedesConfig.
    // Si tu veux un override runtime local, je peux réintroduire une copie ici.
}

void MercedesBridge::processRxMessage(const size_t busIndex, const CANRxFrame& frame, efitick_t nowNt) {
    // Source unique de vérité : config depuis TS
    const auto& mitm  = MercedesConfig::getMitm();     // pass/block/remap/anti-echo/bus
    const auto& sniff = MercedesConfig::getSniffer();  // sniffer + masques

    if (!mitm.enabled) {
        return;
    }

    // Sniffer
    sniffFrame(busIndex, frame, sniff);

    // Relay/MITM
    relayFrame(busIndex, frame, nowNt, mitm);
}

const Stats& MercedesBridge::getStats() {
    return g_stats;
}

#endif // EFI_CAN_SUPPORT