// can_mercedes.h
#pragma once
#include "can.h"
#include "can_listener.h"
#include "mercedes_types.h"
#include "transmission_types.h"   // pour helpers nibble & modes (protos)

// Garde-fou
#ifndef CAN_MERCEDES_H
#define CAN_MERCEDES_H

#if EFI_CAN_SUPPORT

#ifndef CAN_NBC_W202
#define CAN_NBC_W202 5   // index courant de "W202" dans can_nbc_e (cf. rusefi_config)
#endif
#ifndef CAN_NBC_W209
#define CAN_NBC_W209 16  // ajouter W209 en fin d'énum; ajusté par l'auto-généré
#endif

// ======================= Mercedes CAN IDs =======================
// MS (moteur / génériques)
#define CAN_MERCEDES_MS_210h  0x210
#define CAN_MERCEDES_MS_212h  0x212
#define CAN_MERCEDES_MS_268h  0x268
#define CAN_MERCEDES_MS_2F3h  0x2F3
#define CAN_MERCEDES_MS_308h  0x308
#define CAN_MERCEDES_MS_312h  0x312
#define CAN_MERCEDES_MS_608h  0x608
#define CAN_MERCEDES_AAD_580h 0x580

// GS (boîte auto)
#define CAN_MERCEDES_GS_218h  0x218   // Gears/TCC/KD
#define CAN_MERCEDES_GS_338h  0x338   // NAB/NTURBINE (sortie/turbine)
#define CAN_MERCEDES_GS_418h  0x418   // T_GET (temp huile)

// EWM & FDR (intégration boîte)
#define CAN_MERCEDES_EWM_230h 0x230   // Mode/KD (levier/commande)
#define CAN_MERCEDES_FDR_1A0h 0x1A0   // Ratio courante (option)
#define CAN_MERCEDES_FDR_1A8h 0x1A8   // Temp/TCC/Error

// Forward declarations
class CanCycle;

// ======================= TX =======================
class MercedesCanTransmitter {
public:
    MercedesCanTransmitter();
    void onCycle(const CanCycle& cycle);

    // Données moteur / véhicule
    void sendEngineData(uint16_t rpm, uint8_t coolantTemp, uint8_t throttlePosition);
    void sendVehicleSpeed(uint16_t speed);
    void sendGearPosition(uint8_t currentGear, uint8_t targetGear);
    void sendTorqueData(uint16_t actualTorque, uint16_t requestedTorque);
    void sendFuelData(uint16_t fuelConsumption, uint8_t fuelLevel);
    void sendDiagnosticData();
    void sendSystemStatus();

    // Déjà implémentées
    void sendErrorCodes(uint16_t errorCode);
    void sendACData(uint8_t acPressure, bool acCompressorStatus);
    void sendTransmissionStatus();
    // + à la fin de tes déclarations publiques
    void selectMercedesCanBus(uint8_t busNumber); // 1 -> CAN1, 2 -> CAN2
private:
    void sendStandardFrame(uint16_t canId, const uint8_t* data, uint8_t length);
    uint32_t messageCounter{0};
    int      m_cycleCount{0};
    uint8_t m_busIndex{0}; // 0=CAN1, 1=CAN2
};

// Instance globale TX
extern MercedesCanTransmitter mercedesTransmitter;

// ======================= RX =======================
class MercedesCanReceiver : public CanListener {
public:
    MercedesCanReceiver();

    bool acceptFrame(const size_t busIndex, const CANRxFrame& frame) const override;
    void decodeFrame(const CANRxFrame& frame, efitick_t nowNt) override;

private:
    // --- Unpack helpers (offsets en BITS, comme dans tes fichiers .txt) ---
    // Renvoie false si (offset+length) dépasse frame.DLC*8 (sécurité anti-OOB)
    bool tryUnpackBit (const CANRxFrame& frame, uint16_t bitOffset, bool& out) const;
    bool tryUnpackBits(const CANRxFrame& frame, uint16_t bitOffset, uint8_t bitLen, uint32_t& out) const;
    bool tryUnpackByte(const CANRxFrame& frame, uint16_t bitOffset, uint8_t& out) const;
    bool tryUnpackWord(const CANRxFrame& frame, uint16_t bitOffset, uint16_t& out) const;

    // Ancienne API (conserve la signature mais route vers try*)
    bool     unpackBit (const CANRxFrame& frame, uint16_t bitOffset) const;
    uint32_t unpackBits(const CANRxFrame& frame, uint16_t bitOffset, uint8_t bitLen) const;
    uint8_t  unpackByte(const CANRxFrame& frame, uint16_t bitOffset) const;
    uint16_t unpackWord(const CANRxFrame& frame, uint16_t bitOffset) const;

    // --- Handlers MS (moteur/géné) ---
    void processMs210h(const CANRxFrame& frame);
    void processMs212h(const CANRxFrame& frame);
    void processMs308h(const CANRxFrame& frame);
    void processMs608h(const CANRxFrame& frame);

    // --- Handlers GS (boîte) ---
    void processGs218h(const CANRxFrame& frame);
    void processGs338h(const CANRxFrame& frame);
    void processGs418h(const CANRxFrame& frame);  // nouveau

    // --- Handlers EWM/FDR (boîte) ---
    void processEwm230h(const CANRxFrame& frame);
    void processFdr1a0h(const CANRxFrame& frame);
    void processFdr1a8h(const CANRxFrame& frame);
};

// ======================= API config/scheduler =======================
void initMercedesCan();
void initMercedesCanTransmitter();
MercedesCanTransmitter* getMercedesCanTransmitter();
void mercedesTransmitPeriodic();

// Feature toggles / helpers
bool isMercedesCanEnabled();
bool isMercedesTransmissionEnabled();

// Console
void registerMercedesConsoleCommands();

// >>> AJOUTER :
void registerMercedesCanReceiver();

#endif // EFI_CAN_SUPPORT
#endif // CAN_MERCEDES_H
