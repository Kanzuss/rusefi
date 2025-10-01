// can_mercedes.cpp
// === HEAD: includes & helpers =================================================
#include "pch.h"
#include "can_mercedes.h"
#include "can_mercedes_common.h"
#include "can.h"    // CAN_SID/CAN_RTR/CAN_TIMEOUT
#include "hal.h"    // CAND1
#include "sensor.h" // Sensor::get(...)

#if EFI_CAN_SUPPORT

// === Implémentations manquantes / ODR ========================================
MercedesCanTransmitter mercedesTransmitter; // instance globale (ODR unique)

MercedesCanTransmitter::MercedesCanTransmitter()
    : messageCounter(0)
    , m_cycleCount(0) {
}

// 2) Helpers nibbles Mercedes (déclarés dans transmission_types.h)
// NB: mapping à ajuster selon tes traces si besoin
bool mercedesNibbleIsNonDriving(uint8_t raw) {
    switch (raw & 0x0F) {
        case 0xA: // PARK
        case 0xC: // NEUTRAL
        case 0x0: // inconnu
        case 0xF: // réservé / invalide
            return true;
        // case 0xB: return true; // d’écommente si tu veux neutraliser R
        default:
            return false;
    }
}

GearPosition mercedesNibbleToGearPosition(uint8_t raw) {
    switch (raw & 0x0F) {
        case 0x1: return GearPosition::FIRST;
        case 0x2: return GearPosition::SECOND;
        case 0x3: return GearPosition::THIRD;
        case 0x4: return GearPosition::FOURTH;
        case 0x5: return GearPosition::FIFTH;
        case 0x6: return GearPosition::SIXTH;
        case 0x7: return GearPosition::SEVENTH;
        case 0x8: return GearPosition::EIGHTH;
        case 0xB: return GearPosition::REVERSE; // selon mapping EGS
        case 0xC: return GearPosition::NEUTRAL;
        case 0xA: return GearPosition::PARK;
        default:  return GearPosition::UNKNOWN;
    }
}

// 3) isMercedesCanEnabled() utilisé par can_tx.cpp
bool isMercedesCanEnabled() {
    // Activé si au moins un bus CAN a une pin TX configurée
    return (engineConfiguration->canTxPin  != Gpio::Unassigned) ||
           (engineConfiguration->can2TxPin != Gpio::Unassigned);
}

// 4) MercedesCanReceiver : définir au moins un virtuel pour émettre la vtable
MercedesCanReceiver::MercedesCanReceiver()
    : CanListener(0) { // 0 => pas de filtre matériel par défaut
}

bool MercedesCanReceiver::acceptFrame(const size_t /*busIndex*/,
                                      const CANRxFrame& /*frame*/) const {
    // Filtrage minimal: accepte tout -> on filtrera dans decodeFrame si besoin
    return true;
}

void MercedesCanReceiver::decodeFrame(const CANRxFrame& /*frame*/, efitick_t /*nowNt*/) {
    // TODO: route vers tes processMs*/Gs*/Ewm*/Fdr* si tu veux activer le RX ici
    // stub no-op pour satisfaire la vtable
}

// Helper unique: envoi 11 bits sur CAN1 UNIQUEMENT
static inline void sendStd11(uint16_t id, const uint8_t* data, uint8_t len) {
    CANTxFrame frame = {};
#   ifdef STM32H7XX
    frame.std.RTR = 0; // data frame
    frame.std.FDF = 0;
#   else
    frame.RTR = CAN_RTR_DATA;
#   endif
    CAN_SID(frame) = id;
    frame.DLC = len;
    for (uint8_t i = 0; i < len && i < 8; i++) {
        frame.data8[i] = data[i];
    }
    canTransmitTimeout(&CAND1, CAN_ANY_MAILBOX, &frame, CAN_TIMEOUT);
}

// === TX: exemples corrigés ====================================================
void MercedesCanTransmitter::sendVehicleSpeed(uint16_t speed) {
    uint8_t data[8] = {0};
    data[0] = speed & 0xFF;
    data[1] = (speed >> 8) & 0xFF;
    sendStd11(0x200, data, 8);
}

void MercedesCanTransmitter::sendGearPosition(uint8_t currentGear, uint8_t targetGear) {
    uint8_t data[8] = {0};
    data[2] = ((targetGear & 0x0F) << 4) | (currentGear & 0x0F);
    data[3] = 0x80;
    sendStd11(0x218, data, 8);
}

void MercedesCanTransmitter::sendTorqueData(uint16_t actualTorque, uint16_t requestedTorque) {
    uint8_t data[8] = {0};
    const uint32_t tAct = actualTorque   * 4;
    const uint32_t tReq = requestedTorque * 4;
    data[2] = (tAct >> 8) & 0x1F; data[3] = tAct & 0xFF;
    data[4] = (tReq >> 8) & 0x1F; data[5] = tReq & 0xFF;
    sendStd11(0x212, data, 8);
}

void MercedesCanTransmitter::sendFuelData(uint16_t fuelConsumption, uint8_t fuelLevel) {
    uint8_t data[8] = {0};
    data[5] = fuelConsumption & 0xFF;
    data[6] = (fuelConsumption >> 8) & 0xFF;
    data[7] = fuelLevel;
    sendStd11(0x608, data, 8);
}

void MercedesCanTransmitter::sendDiagnosticData() {
    uint8_t data[8] = {0};
    // vBatt via Sensor model
    const float vb = Sensor::get(SensorType::BatteryVoltage).value_or(12.0f);
    data[0] = (uint8_t)(vb * 10.0f);
    data[1] = 25;
    data[2] = 1;
    sendStd11(0x7E1, data, 8);
}

void MercedesCanTransmitter::sendSystemStatus() {
    uint8_t data[8] = {0};
    data[0] = 0x01;
    data[1] = engine->rpmCalculator.isRunning() ? 0x01 : 0x00;
    sendStd11(0x7E2, data, 8);
}

// === Boucle périodique: bascule lectures sur Sensor::get(...) =================
void mercedesTransmitPeriodic() {
    if (!isMercedesCanEnabled()) return;

    const efitick_t nowNt = getTimeNowNt();
    static efitick_t tEngine = 0, tVss = 0, tDiag = 0;

    if (nowNt - tEngine > MS2NT(100)) {
        const uint16_t rpm = (uint16_t)Sensor::get(SensorType::Rpm).value_or(0.0f);
        const uint8_t  clt = (uint8_t) Sensor::get(SensorType::Clt).value_or(0.0f);
        const uint8_t  tps = (uint8_t) Sensor::get(SensorType::Tps1).value_or(0.0f);
        mercedesTransmitter.sendEngineData(rpm, clt, tps);
        tEngine = nowNt;
    }

    if (nowNt - tVss > MS2NT(200)) {
        const uint16_t vss = (uint16_t)Sensor::get(SensorType::VehicleSpeed).value_or(0.0f);
        mercedesTransmitter.sendVehicleSpeed(vss);
        tVss = nowNt;
    }

    if (nowNt - tDiag > MS2NT(1000)) {
        mercedesTransmitter.sendDiagnosticData();
        mercedesTransmitter.sendSystemStatus();
        tDiag = nowNt;
    }

    EngineState* state = getEngineState();
    if (state && state->mercedesTransmissionOk) {
        mercedesTransmitter.sendGearPosition(
            (uint8_t)state->mercedesActualGear,
            (uint8_t)state->mercedesTargetGear
        );
    }
    if (state) {
        mercedesTransmitter.sendTorqueData(
            (uint16_t)state->mercedesTorqueRequest,
            (uint16_t)state->mercedesTorqueReplacement
        );
    }
}

void MercedesCanTransmitter::sendEngineData(uint16_t rpm, uint8_t coolantTemp, uint8_t throttlePosition) {
    uint8_t data[8] = {0};
    data[1] = (rpm >> 8) & 0xFF;
    data[2] = rpm & 0xFF;
    data[5] = coolantTemp;
    data[6] = throttlePosition;
    data[0] = messageCounter & 0x0F;
    sendStd11(0x308, data, 8);
    messageCounter++; // compteur 0..15
}

// === Helper état transmission ================================================
bool isMercedesTransmissionEnabled() {
    EngineState* state = getEngineState();
    return state && state->mercedesTransmissionOk;
}

