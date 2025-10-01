#include "pch.h"
#include "can_mercedes_tx.h"
#include "can_mercedes.h"
#include "engine.h"
#include "sensor.h"

#if EFI_CAN_SUPPORT

static MercedesCanTransmitter mercedesTx;

MercedesCanTransmitter::MercedesCanTransmitter()
    : m_cycleCount(0) {
}

void MercedesCanTransmitter::onCycle(const CanCycle& cycle) {
    if (!isMercedesCanEnabled()) {
        return;
    }
    
    m_cycleCount++;
    
    // Send engine data every 100ms (aligned with existing CAN cycle)
    if (cycle.isInterval(CI::_100ms)) {
        sendEngineData();
        sendTorqueData();
        
        // Send gear position when transmission is automatic
        if (engineConfiguration->transmissionType == TransmissionType::AUTOMATIC) {
            sendGearPosition();
        }
    }
    
    // Send vehicle speed every 200ms
    if (cycle.isInterval(CI::_200ms)) {
        sendVehicleSpeed();
    }
    
    // Send diagnostic data every 1000ms
    if (cycle.isInterval(CI::_1000ms)) {
        sendDiagnosticData();
        sendSystemStatus();
        sendFuelData();
    }

    // Send transmission data every 100ms for automatic transmissions
    if (cycle.isInterval(CI::_100ms) && 
        engineConfiguration->transmissionType == TransmissionType::AUTOMATIC) {
        sendTransmissionStatus();
    }
    
}

void MercedesCanTransmitter::sendEngineData() {
    uint16_t rpm = (uint16_t)engine->rpmCalculator.getRpm();
    uint8_t coolantTemp = (uint8_t)engine->sensors.clt;
    uint8_t throttlePosition = (uint8_t)engine->engineState.tps;
    
    uint8_t data[8] = {0};
    
    // Engine RPM (bytes 1-2, little endian)
    data[1] = (rpm >> 8) & 0xFF;
    data[2] = rpm & 0xFF;
    
    // Coolant temperature (byte 5)
    data[5] = coolantTemp;
    
    // Throttle position (byte 6)
    data[6] = throttlePosition;
    
    // Message counter (byte 0)
    data[0] = m_cycleCount & 0x0F;
    
    // Send using existing CAN framework
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x308; // Mercedes engine data ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendVehicleSpeed() {
    uint16_t speed = (uint16_t)engine->sensors.vehicleSpeed;
    
    uint8_t data[8] = {0};
    data[0] = speed & 0xFF;
    data[1] = (speed >> 8) & 0xFF;
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x200; // Mercedes vehicle speed ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendGearPosition() {
    uint8_t currentGear = engineConfiguration->currentGear;
    uint8_t targetGear = engine->engineState.mercedesTargetGear;
    
    uint8_t data[8] = {0};
    data[2] = ((targetGear & 0x0F) << 4) | (currentGear & 0x0F);
    data[3] = 0x80; // Transmission OK
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x218; // Mercedes gear position ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendTorqueData() {
    uint16_t actualTorque = (uint16_t)engine->engineState.mercedesTorqueRequest;
    uint16_t requestedTorque = (uint16_t)engine->engineState.mercedesTorqueReplacement;
    
    uint8_t data[8] = {0};
    uint32_t torqueActual = actualTorque * 4;
    uint32_t torqueRequested = requestedTorque * 4;
    
    data[2] = (torqueActual >> 8) & 0x1F;
    data[3] = torqueActual & 0xFF;
    data[4] = (torqueRequested >> 8) & 0x1F;
    data[5] = torqueRequested & 0xFF;
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x212; // Mercedes torque data ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendFuelData() {
    uint16_t fuelConsumption = (uint16_t)engine->engineState.mercedesFuelConsumption;
    uint8_t fuelLevel = (uint8_t)engine->sensors.fuelLevel;
    
    uint8_t data[8] = {0};
    data[5] = fuelConsumption & 0xFF;
    data[6] = (fuelConsumption >> 8) & 0xFF;
    data[7] = fuelLevel;
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x608; // Mercedes fuel data ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendDiagnosticData() {
    uint8_t data[8] = {0};
    data[0] = (uint8_t)(getVBatt() * 10); // System voltage in 0.1V units
    data[1] = 25; // ECU temperature
    data[2] = 1;  // Software major version
    data[3] = 0;  // Software minor version
    data[4] = 0;  // Software patch version
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x7E1; // Diagnostic message ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

void MercedesCanTransmitter::sendSystemStatus() {
    uint8_t data[8] = {0};
    data[0] = 0x01; // System OK
    data[1] = engine->rpmCalculator.isRunning() ? 0x01 : 0x00;
    data[2] = 0x00; // No faults
    
    CANTxFrame frame;
    frame.IDE = CAN_IDE_STD;
    frame.SID = 0x7E2; // System status ID
    frame.DLC = 8;
    memcpy(frame.data8, data, 8);
    
    canSendFrame(&frame, 0);
}

// Send transmission status messages
void MercedesCanTransmitter::sendTransmissionStatus() {
    if (engineConfiguration->transmissionType != TransmissionType::AUTOMATIC) {
        return;
    }
    
    // Send current gear and mode
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(transmissionState.currentGear);
    data[1] = static_cast<uint8_t>(transmissionState.currentMode);
    data[2] = transmissionState.fluidTemperature;
    data[3] = transmissionState.torqueConverterLocked ? 0x01 : 0x00;
    
    sendStandardFrame(0x1A8, data, 8); // Transmission status
    
    // Send gear ratio information
    uint8_t ratioData[8] = {0};
    uint16_t ratioValue = (uint16_t)(engine->engineState.currentGearRatio * 1000);
    ratioData[0] = transmissionState.gearRatioIndex;
    ratioData[2] = (ratioValue >> 8) & 0xFF;
    ratioData[3] = ratioValue & 0xFF;
    
    sendStandardFrame(0x1A0, ratioData, 8); // Gear ratio info
}

void initMercedesCanTransmitter() {
    // Initialization handled by constructor
}

MercedesCanTransmitter* getMercedesCanTransmitter() {
    return &mercedesTx;
}

#endif // EFI_CAN_SUPPORT