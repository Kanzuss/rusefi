#include "pch.h"
#include "can_mercedes.h"
#include "can_mercedes_common.h"  // getCanId()
#include "engine_state.h"         // pour écrire dans EngineState
#include "engine.h"               // rpmCalculator
#include "sensor.h"
#include "transmission_types.h"   // helpers nibble names (protos)

#if EFI_CAN_SUPPORT

// ======================= Instance globale =======================
MercedesCanReceiver mercedesCanReceiver;

// ======================= Ctor =======================
MercedesCanReceiver::MercedesCanReceiver()
    : CanListener(0) {}

// ======================= Unpack helpers (robustes) =======================
static inline uint16_t bitsAvailable(const CANRxFrame& f) {
    return static_cast<uint16_t>(f.DLC) * 8U;
}

bool MercedesCanReceiver::tryUnpackBit(const CANRxFrame& frame, uint16_t bitOffset, bool& out) const {
    if (bitOffset >= bitsAvailable(frame)) return false;
    const uint16_t byteIndex = bitOffset / 8U;
    const uint8_t  bitIndex  = bitOffset % 8U;
    out = (((frame.data8[byteIndex] >> bitIndex) & 0x01U) != 0);
    return true;
}

bool MercedesCanReceiver::tryUnpackBits(const CANRxFrame& frame, uint16_t bitOffset, uint8_t bitLen, uint32_t& out) const {
    out = 0;
    if (bitLen == 0) return true;
    if ((uint32_t)bitOffset + bitLen > bitsAvailable(frame)) return false;
    for (uint8_t i = 0; i < bitLen; i++) {
        bool b;
        if (!tryUnpackBit(frame, bitOffset + i, b)) return false;
        if (b) out |= (1u << i);
    }
    return true;
}

bool MercedesCanReceiver::tryUnpackByte(const CANRxFrame& frame, uint16_t bitOffset, uint8_t& out) const {
    if ((uint32_t)bitOffset + 8U > bitsAvailable(frame)) return false;
    out = frame.data8[bitOffset / 8U];
    return true;
}

bool MercedesCanReceiver::tryUnpackWord(const CANRxFrame& frame, uint16_t bitOffset, uint16_t& out) const {
    if ((uint32_t)bitOffset + 16U > bitsAvailable(frame)) return false;
    const uint16_t byteIndex = bitOffset / 8U;
    out = (static_cast<uint16_t>(frame.data8[byteIndex]) << 8)
        |  static_cast<uint16_t>(frame.data8[byteIndex + 1]);
    return true;
}

// --- Ancienne API conservée (route vers try*) ---
bool MercedesCanReceiver::unpackBit(const CANRxFrame& frame, uint16_t bitOffset) const {
    bool v=false; (void)tryUnpackBit(frame, bitOffset, v); return v;
}
uint32_t MercedesCanReceiver::unpackBits(const CANRxFrame& frame, uint16_t bitOffset, uint8_t bitLen) const {
    uint32_t v=0; (void)tryUnpackBits(frame, bitOffset, bitLen, v); return v;
}
uint8_t MercedesCanReceiver::unpackByte(const CANRxFrame& frame, uint16_t bitOffset) const {
    uint8_t v=0; (void)tryUnpackByte(frame, bitOffset, v); return v;
}
uint16_t MercedesCanReceiver::unpackWord(const CANRxFrame& frame, uint16_t bitOffset) const {
    uint16_t v=0; (void)tryUnpackWord(frame, bitOffset, v); return v;
}

// ======================= Filtrage des trames =======================
bool MercedesCanReceiver::acceptFrame(const size_t /*busIndex*/, const CANRxFrame& frame) const {
    if (!isMercedesCanEnabled()) {
        return false;
    }
    const uint32_t id = getCanId(frame);
    switch (id) {
        // Moteur / génériques
        case CAN_MERCEDES_MS_210h:
        case CAN_MERCEDES_MS_212h:
        case CAN_MERCEDES_MS_268h:
        case CAN_MERCEDES_MS_2F3h:
        case CAN_MERCEDES_MS_308h:
        case CAN_MERCEDES_MS_312h:
        case CAN_MERCEDES_MS_608h:
        case CAN_MERCEDES_AAD_580h:
        // Transmission
        case CAN_MERCEDES_GS_218h:
        case CAN_MERCEDES_GS_338h:
        case CAN_MERCEDES_GS_418h: // nouveau
        case CAN_MERCEDES_EWM_230h:
        case CAN_MERCEDES_FDR_1A0h:
        case CAN_MERCEDES_FDR_1A8h:
            return true;
        default:
            return false;
    }
}

// ======================= Dispatch =======================
void MercedesCanReceiver::decodeFrame(const CANRxFrame& frame, efitick_t /*nowNt*/) {
    const uint32_t id = getCanId(frame);
    switch (id) {
        // ---- Moteur / MS ----
        case CAN_MERCEDES_MS_210h: processMs210h(frame); break;
        case CAN_MERCEDES_MS_212h: processMs212h(frame); break;
        case CAN_MERCEDES_MS_308h: processMs308h(frame); break;
        case CAN_MERCEDES_MS_608h: processMs608h(frame); break;
        // ---- Transmission ----
        case CAN_MERCEDES_GS_218h: processGs218h(frame); break;
        case CAN_MERCEDES_GS_338h: processGs338h(frame); break;
        case CAN_MERCEDES_GS_418h: processGs418h(frame); break;
        case CAN_MERCEDES_EWM_230h: processEwm230h(frame); break;
        case CAN_MERCEDES_FDR_1A0h: processFdr1a0h(frame); break;
        case CAN_MERCEDES_FDR_1A8h: processFdr1a8h(frame); break;
        default: break;
    }
}

// ======================= Handlers MS =======================
// MS_210h : PW (pedale), GMAX/GMIN, SLV, KD, etc.
void MercedesCanReceiver::processMs210h(const CANRxFrame& frame) {
    auto& es = *getEngineState();
    uint32_t u=0;
    bool kd=false;
    if (tryUnpackBits(frame, 16, 8, u)) es.mercedesPedalPosition = static_cast<uint8_t>(u); // PW 16..23
    if (tryUnpackBits(frame, 10, 3, u)) es.mercedesGearMax       = static_cast<uint8_t>(u); // GMAX 10..12
    if (tryUnpackBits(frame, 13, 3, u)) es.mercedesGearMin       = static_cast<uint8_t>(u); // GMIN 13..15
    if (tryUnpackBits(frame,  1, 4, u)) es.mercedesSlvMs         = static_cast<uint8_t>(u); // SLV 1..4
    if (tryUnpackBit (frame, 37, kd))   es.mercedesKickdownStatus = kd;                     // KD bit 37

    if (engineConfiguration && engineConfiguration->verboseCan) {
        efiPrintf("MS_210h: PW=%u GMAX=%u GMIN=%u SLV=%u KD=%d",
            es.mercedesPedalPosition, es.mercedesGearMax, es.mercedesGearMin, es.mercedesSlvMs, (int)kd);
    }
}

// MS_212h : NMOTS, M_FV, M_FEV
void MercedesCanReceiver::processMs212h(const CANRxFrame& frame) {
    auto& es = *getEngineState();
    uint16_t rpm=0;
    uint32_t v=0;
    if (tryUnpackWord(frame, 0, rpm))  es.mercedesEngineRpm       = rpm;          // NMOTS 0..15
    if (tryUnpackBits(frame,19,13, v)) es.mercedesTorqueRequest   = (uint16_t)v;  // M_FV 19..31
    if (tryUnpackBits(frame,35,13, v)) es.mercedesTorqueReplacement= (uint16_t)v; // M_FEV 35..47
    if (engineConfiguration && engineConfiguration->verboseCan) {
        efiPrintf("MS_212h: RPM=%u M_FV=%u M_FEV=%u",
            es.mercedesEngineRpm, es.mercedesTorqueRequest, es.mercedesTorqueReplacement);
    }
}

void MercedesCanReceiver::processMs308h(const CANRxFrame& /*frame*/) {
    // TODO: exploiter T_OEL / OEL_FS / OEL_QUAL / flags si utile
}
void MercedesCanReceiver::processMs608h(const CANRxFrame& /*frame*/) {
    // TODO: exploiter T_MOT / T_LUFT / FCOD_* / VB si utile
}

// ======================= Handlers GS (boîte) =======================
// GS_218h : GZC (target), GIC (actual), TCC bits, KD
void MercedesCanReceiver::processGs218h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint32_t tg=0, cg=0;
    bool tccSlip=false, tccOpen=false, tccClosed=false, kd=false;
    (void)tryUnpackBits(frame, 16, 4, tg); // GZC 16..19
    (void)tryUnpackBits(frame, 20, 4, cg); // GIC 20..23
    (void)tryUnpackBit (frame, 24, tccSlip);   // K_S_B
    (void)tryUnpackBit (frame, 25, tccOpen);   // K_O_B
    (void)tryUnpackBit (frame, 26, tccClosed); // K_G_B
    (void)tryUnpackBit (frame, 37, kd);        // KD

    es.mercedesTargetGear             = static_cast<uint8_t>(tg);
    es.mercedesActualGear             = static_cast<uint8_t>(cg);
    es.mercedesTorqueConverterLocked  = tccClosed;
    if (kd) es.mercedesKickdownStatus = true; // OR logique

    const GearPosition gTargetUi = mercedesNibbleToGearPosition(es.mercedesTargetGear);
    const GearPosition gActualUi = mercedesNibbleToGearPosition(es.mercedesActualGear);
    if (engineConfiguration->verboseCan) {
        efiPrintf("GS_218h: TG=%u(%s) CG=%u(%s) TCC[slip=%d open=%d closed=%d] KD=%d",
            es.mercedesTargetGear, getGearPositionName(gTargetUi),
            es.mercedesActualGear, getGearPositionName(gActualUi),
            (int)tccSlip, (int)tccOpen, (int)tccClosed, (int)kd);
    }
}

// GS_338h : NAB=output speed (0..15), NTURBINE=48..63
void MercedesCanReceiver::processGs338h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint16_t outRpm=0, turbRpm=0;
    (void)tryUnpackWord(frame, 0,  outRpm);  // NAB
    (void)tryUnpackWord(frame, 48, turbRpm); // NTURBINE
    es.mercedesTransmissionOutputRpm = outRpm;
    es.mercedesTurbineRpm            = turbRpm;
    const float engRpm = engine->rpmCalculator.getRaw();
    es.mercedesTorqueConverterSlip   = (engRpm > 0.0f) ? (static_cast<float>(turbRpm) / engRpm) : 0.0f;

    if (engineConfiguration->verboseCan) {
        efiPrintf("GS_338h: Out=%u Turb=%u Slip=%.3f", outRpm, turbRpm, es.mercedesTorqueConverterSlip);
    }
}

// GS_418h : T_GET (temp huile boîte) = 16..23
void MercedesCanReceiver::processGs418h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint8_t tget=0;
    if (tryUnpackByte(frame, 16, tget)) {
        if (tget > 0) es.mercedesTransmissionTemp = tget;
        if (engineConfiguration->verboseCan) {
            efiPrintf("GS_418h: T_GET=%uC", tget);
        }
    }
}

// ======================= Handlers EWM/FDR =======================
// EWM_230h : mode (8..10), KD (11) → EngineState
void MercedesCanReceiver::processEwm230h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint32_t modeRaw=0;
    bool kd=false;
    (void)tryUnpackBits(frame, 8, 3, modeRaw);
    (void)tryUnpackBit (frame,11, kd);
    es.mercedesTransmissionMode = static_cast<uint8_t>(modeRaw);
    if (kd) es.mercedesKickdownStatus = true;

    const TransmissionMode modeUi = mercedesModeFromEwm(static_cast<uint8_t>(modeRaw));
    if (engineConfiguration->verboseCan) {
        efiPrintf("EWM_230h: ModeRaw=%u(%s) KD=%d",
            (unsigned)modeRaw, getTransmissionModeName(modeUi), (int)kd);
    }
}

// FDR_1A0h : ratio (16..31) /1000
void MercedesCanReceiver::processFdr1a0h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint16_t raw=0;
    if (tryUnpackWord(frame, 16, raw)) {
        es.mercedesCurrentGearRatio = static_cast<float>(raw) / 1000.0f;
        if (engineConfiguration->verboseCan) {
            efiPrintf("FDR_1A0h: Ratio=%.3f", es.mercedesCurrentGearRatio);
        }
    }
}

// FDR_1A8h : temp (0..7), TCC locked (8), err (16..23)
void MercedesCanReceiver::processFdr1a8h(const CANRxFrame& frame) {
    if (!engineConfiguration || !engineConfiguration->enableMercedesTransmission) return;
    auto& es = *getEngineState();
    uint8_t t=0; bool tcc=false; uint32_t err=0;
    (void)tryUnpackByte(frame, 0,  t);
    (void)tryUnpackBit (frame, 8,  tcc);
    (void)tryUnpackBits(frame,16, 8, err);
    if (t > 0) es.mercedesTransmissionTemp = t;
    es.mercedesTorqueConverterLocked = tcc;
    if (engineConfiguration->verboseCan) {
        efiPrintf("FDR_1A8h: Temp=%uC TCCLocked=%d Err=0x%02X",
            t, (int)tcc, (unsigned)err);
    }
}

#endif // EFI_CAN_SUPPORT