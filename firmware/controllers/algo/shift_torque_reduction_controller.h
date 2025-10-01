//shift_torque_reduction_controller.h
#pragma once

// IMPORTANT : ne pas inclure "engine.h" ici pour éviter le cycle engine.h <-> ce header
#include "engine_state.h"                              // types de base (Timer...) + accès à EngineState
#include "system/efi_gpio.h"
#include "shift_torque_reduction_state_generated.h"

#if EFI_CAN_SUPPORT
#include "can_mercedes.h"   // isMercedesTransmissionEnabled()
#include "mercedes_types.h" // enums Mercedes si besoin
#endif

class ShiftTorqueReductionController {
public:
    // État exposé (UI/Lua)
    shift_torque_reduction_state_s state{};
    // AJOUTER si tu veux la fonction getCurrentPrndl()
    char getCurrentPrndl() const;

    void init();
    void update();

    float getSparkSkipRatio() const;
    float getTorqueReductionIgnitionRetard() const;

#if EFI_CAN_SUPPORT
    // Conditions/état côté CAN (boîte)
    void   updateCanConditions();
    void   updateCanTriggerState();
    int8_t getCurrentGear() const;
    bool   isCanShiftActive() const;

    struct CanShiftStatus {
        bool    shiftInProgress;
        int8_t  currentGear;
        int8_t  targetGear;
        bool    torqueConverterLocked;
        bool    kickdownActive;
        uint8_t fluidTemperature;
        uint8_t transmissionMode;
        bool    transmissionEnabled;
    };
    CanShiftStatus getCanShiftStatus() const;
#endif

    // PUBLIC: variables consultables (Lua)
    bool isBelowTemperatureThreshold      = false;
    bool isTorqueReductionTriggerPinValid = false;
    bool torqueReductionTriggerPinState   = false;
    bool isTimeConditionSatisfied         = false;
    bool isRpmConditionSatisfied          = false;
    bool isAppConditionSatisfied          = false;
    bool isFlatShiftConditionSatisfied    = false;

private:
    void updateTriggerPinState();
    void updateTriggerPinState(const switch_input_pin_e pin,
                               const pin_input_mode_e   mode,
                               const bool               invalidPinState);

    void updateTimeConditionSatisfied();
    void updateRpmConditionSatisfied();
    void updateAppConditionSatisfied();

    // Timer : fourni via engine_state.h (ses includes internes)
    Timer m_pinTriggeredTimer;
    bool  isCanConditionSatisfied = false;
};
