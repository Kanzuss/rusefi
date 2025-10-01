#include "mercedes7226.h"
#include "engine_configuration.h"
#include "can_registry.h"

// IDs vus dans ton can_data_ECM.txt
static constexpr uint32_t ID_MS_210h = 0x210;
static constexpr uint32_t ID_MS_212h = 0x212;
static constexpr uint32_t ID_MS_312h = 0x312;

static uint32_t baudEnumToHz(uint8_t enumVal) {
    // map sur le can_baudrate_e ("33.33","50","83.33","100","125","250","500","1000")
    switch (enumVal) {
        case 0:  return 33333;
        case 1:  return 50000;
        case 2:  return 83333;
        case 3:  return 100000;
        case 4:  return 125000;
        case 5:  return 250000;
        case 6:  return 500000;
        default: return 1000000;
    }
}

Mercedes7226Can::Mercedes7226Can(const Mercedes7226Config& cfg) : cfg_(cfg) {}

bool Mercedes7226Can::init() {
    if (!canHwSetBitrate(cfg_.canBusIndex, cfg_.bitrate)) {
        return false;
    }
    canRegisterRxHandler(cfg_.canBusIndex, this{ onRx(f); });
    ready_ = true;
    return true;
}

void Mercedes7226Can::periodic10ms() {
    if (!ready_) return;

    // TX périodiques vers EGS
    tx_MS_212h();
    tx_MS_312h();
    tx_MS_210h();

    // Exemple (à brancher sur ton gestionnaire couple):
    // if (egsTorqueReq_ < 1.0f) applyTorqueReduction(egsTorqueReq_);
}

void Mercedes7226Can::tx_MS_212h() {
    CANTxFrame t{};
    t.id  = ID_MS_212h;
    t.dlc = 8;

    // NMOTS: 16b @ offset 0 (échelle exacte à confirmer DBC)
    const uint16_t rpm = (uint16_t)clampF(0, 65535, engine->rpmCalculator.getRpm());
    t.data8[0] = (rpm >> 8) & 0xFF;
    t.data8[1] = rpm & 0xFF;

    // M_EGS_E / M_EGS_Q: bits d’“enable” et “ack” torque request (offsets bit à caler DBC)
    // Placeholder: positionnés en fin de trame pour démarrer les essais
    t.data8[6] = 0x01; // e.g. ack
    t.data8[7] = 0x01; // e.g. enable

    canTransmit(cfg_.canBusIndex, t);
}

void Mercedes7226Can::tx_MS_312h() {
    CANTxFrame t{};
    t.id  = ID_MS_312h;
    t.dlc = 8;

    // M_STA / M_MAX / M_MIN (packing 13b dans DBC Mercedes -> ici 16b simplifiés)
    const uint16_t m_sta = (uint16_t)clampF(0, 1000, engine->torqueModel.estimatedEngineTorqueNm());
    const uint16_t m_max = (uint16_t)clampF(0, 1000, engine->torqueModel.availableEngineTorqueNm());
    const uint16_t m_min = 0;

    t.data8[0] = (m_sta >> 8) & 0xFF; t.data8[1] = m_sta & 0xFF;
    t.data8[2] = (m_max >> 8) & 0xFF; t.data8[3] = m_max & 0xFF;
    t.data8[4] = (m_min >> 8) & 0xFF; t.data8[5] = m_min & 0xFF;
    t.data8[6] = 0; t.data8[7] = 0;

    canTransmit(cfg_.canBusIndex, t);
}

void Mercedes7226Can::tx_MS_210h() {
    CANTxFrame t{};
    t.id  = ID_MS_210h;
    t.dlc = 8;

    // PW (pédale) @ offset 16 len 8 -> 0..255 (placeholder position)
    const uint8_t pedal = (uint8_t)clampF(0, 255, engine->sensors.pedalPercent() * 2.55f);

    // Placement placeholder simple: [2]=pedal, [3]=flags
    t.data8[0] = 0; t.data8[1] = 0;
    t.data8[2] = pedal;
    // flags: kickdown (KD_MS), idle (LL) -> à packer bit-exact selon DBC
    t.data8[3] = 0;

    canTransmit(cfg_.canBusIndex, t);
}

void Mercedes7226Can::onRx(const CANRxFrame& f) {
    handleRx(f);
}

void Mercedes7226Can::handleRx(const CANRxFrame& f) {
    // TODO: décoder les trames EGS->ECM (PRND, gear current, TCC, torque request, etc.)
    // Exemple: currentGear_/tccLocked_/egsTorqueReq_ à renseigner ici.
    (void)f;
}
