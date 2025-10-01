// controllers/can/can_mercedes_tx.cpp  (PATCH)
#include "pch.h"
#include "can_mercedes.h"
#include "engine.h"
#include "sensor.h"
#include "engine_state.h"

#if EFI_CAN_SUPPORT

// ... constructeur inchangé ...

void MercedesCanTransmitter::onCycle(const CanCycle& cycle) {
    if (!isMercedesCanEnabled()) {
        return;
    }

    // CanCycle::isInterval(...) n'est PAS const => on fait une copie locale
    CanCycle c = cycle;

    // Transmission status (ex 100 ms)
    if (c.isInterval(CI::_100ms) && getEngineState()->mercedesTransmissionOk) {
        sendTransmissionStatus();
    }

    // Engine + torque, toutes les 100 ms
    if (c.isInterval(CI::_100ms)) {
        // >>> remplace l'appel sans paramètres par la version avec arguments
        const uint16_t rpm  = (uint16_t)engine->rpmCalculator.getRpm();
        const uint8_t  clt  = (uint8_t)engine->sensors.clt;
        const uint8_t  tps  = (uint8_t)engine->engineState.tps;
        sendEngineData(rpm, clt, tps);

        // Torque: utilise ton état existant
        const uint16_t tqAct = (uint16_t)getEngineState()->mercedesTorqueRequest;
        const uint16_t tqReq = (uint16_t)getEngineState()->mercedesTorqueReplacement;
        sendTorqueData(tqAct, tqReq);

        if (getEngineState()->mercedesTransmissionOk) {
            const uint8_t gCur = getEngineState()->mercedesActualGear;
            const uint8_t gTgt = getEngineState()->mercedesTargetGear;
            sendGearPosition(gCur, gTgt);
        }
    }

    // Vehicle speed, toutes les 200 ms
    if (c.isInterval(CI::_200ms)) {
        sendVehicleSpeed((uint16_t)engine->sensors.vehicleSpeed);
    }

    // Diagnostic + fuel, toutes les 1000 ms
    if (c.isInterval(CI::_1000ms)) {
        sendDiagnosticData();

        // >>> remplace l'appel sans paramètres par la version avec arguments
        const uint16_t fuelCons = (uint16_t)getEngineState()->mercedesFuelConsumption;
        const uint8_t  fuelLvl  = (uint8_t)engine->sensors.fuelLevel;
        sendFuelData(fuelCons, fuelLvl);
    }
    ++m_cycleCount;
}

void MercedesCanTransmitter::sendTransmissionStatus() {
    if (!getEngineState()->mercedesTransmissionOk) {
        return;
    }
    uint8_t data[8] = {0};
    data[0] = getEngineState()->mercedesActualGear;
    data[1] = getEngineState()->mercedesTransmissionMode;
    data[2] = getEngineState()->mercedesTransmissionTemp;
    data[3] = getEngineState()->mercedesTorqueConverterLocked ? 0x01 : 0x00;

    // 0x1A8: status (temp, lockup…)
    sendStandardFrame(0x1A8, data, 8);

    // 0x1A0: ratio courant (utilise mercedesCurrentGearRatio)
    uint8_t ratioData[8] = {0};
    const uint16_t ratioValue = (uint16_t)(engine->engineState.mercedesCurrentGearRatio * 1000);
    ratioData[2] = (ratioValue >> 8) & 0xFF;
    ratioData[3] =  ratioValue       & 0xFF;
    sendStandardFrame(0x1A0, ratioData, 8);
}

// ⚠️ SUPPRIMER les anciennes implémentations « sans paramètres »
// void MercedesCanTransmitter::sendEngineData() {...}
// void MercedesCanTransmitter::sendFuelData()  {...}
// Elles entraient en conflit avec le header qui déclare des versions à paramètres.

// Diagnostic: remplace getVBatt() et canSendFrame
void MercedesCanTransmitter::sendDiagnosticData() {
    uint8_t data[8] = {0};
    const float vb = Sensor::get(SensorType::Vbatt).value_or(12.0f); // <- nouveau
    data[0] = (uint8_t)(vb * 10.0f);
    data[1] = 25;
    data[2] = 1;
    // et utilise notre wrapper d'envoi
    sendStandardFrame(0x7E1, data, 8);
}

void MercedesCanTransmitter::sendSystemStatus() {
    uint8_t data[8] = {0};
    data[0] = 0x01;
    data[1] = engine->rpmCalculator.isRunning() ? 0x01 : 0x00;
    sendStandardFrame(0x7E2, data, 8);
}

#endif // EFI_CAN_SUPPORT
