/**
 * @file engine_state.h
 * @brief One header which acts as gateway to current engine state
 *
 * @date Dec 20, 2013
 * (c) 2012-2020
 */
#pragma once

#include "engine_parts.h"
#include "engine_state_generated.h"
#include "trigger_decoder.h"
#include "mercedes_types.h" // types forts pour les enums Mercedes

class EngineState : public engine_state_s {
public:
    EngineState();
    void periodicFastCallback();
    void updateTChargeK(float rpm, float tps);
    void updateSparkSkip();

    /**
     * it's important for wrapAngle() that engineCycle field never has zero
     * always 360 or 720, never zero
     */
    angle_t engineCycle{ getEngineCycle(FOUR_STROKE_CRANK_SENSOR) };

    bool   useOddFireWastedSpark = false;
    float  injectionStage2Fraction = 0;

    Timer  crankingTimer{};
    Timer  undervoltageCrankingTimer{};

    WarningCodeState warnings{};

    // Estimated airflow based on whatever airmass model is active
    float airflowEstimate = 0;

    float auxValveStart = 0;
    float auxValveEnd   = 0;

    /**
     * MAP averaging angle start, in relation to '0' trigger index index
     */
    angle_t mapAveragingStart[MAX_CYLINDER_COUNT]{};
    angle_t mapAveragingDuration = 0;

    /**
     * timing advance is angle distance before Top Dead Center (TDP),
     * i.e. "10 degree timing advance" means "happens 10 degrees before TDC"
     */
    angle_t timingAdvance[MAX_CYLINDER_COUNT]{};

    // Angle between firing the main (primary) spark and the secondary (trailing) spark
    angle_t trailingSparkAngle = 0;

    Timer timeSinceLastTChargeK{};

    /**
     * Raw fuel injection duration produced by current fuel algorithm, without any correction
     */
    floatms_t baseFuel = 0;

    /**
     * TPS acceleration: extra fuel amount
     */
    floatms_t tpsAccelEnrich = 0;

    /**
     * Each individual fuel injection duration for current engine cycle, without wall wetting
     * including everything including injector lag, both cranking and running
     * @see getInjectionDuration()
     */
    floatms_t injectionDuration       = 0;
    floatms_t injectionDurationStage2 = 0;
    angle_t   injectionOffset         = 0;

    multispark_state multispark{};
    bool shouldUpdateInjectionTiming = true;

    // =========================================================================
    // Mercedes CAN Specific State Variables (centralized in EngineState)
    // =========================================================================
#if EFI_CAN_SUPPORT
    // --- MS_210h signals ---
    uint8_t  mercedesSlvMs         = 0; // SLV_MS: switching line shift MS
    uint8_t  mercedesGearMax       = 0; // GMAX_MS: gear upper limit
    uint8_t  mercedesGearMin       = 0; // GMIN_MS: gear lower limit
    uint8_t  mercedesPedalPosition = 0; // PW: pedal value

    // --- MS_212h signals ---
    uint16_t mercedesTorqueRequest     = 0; // M_FV: driver torque request
    uint16_t mercedesTorqueReplacement = 0; // M_FEV: replacement torque

    // --- MS_308h engine/oil ---
    uint16_t mercedesEngineRpm   = 0; // NMOT: engine speed
    uint8_t  mercedesOilTemp     = 0; // T_OEL: oil temperature
    uint8_t  mercedesOilLevel    = 0; // OEL_FS: oil level
    uint8_t  mercedesOilQuality  = 0; // OEL_QUAL: oil quality
    bool     mercedesOilWarning      = false; // OEL_KL
    bool     mercedesCoolantWarning  = false; // TEMP_KL
    bool     mercedesGlowPlugWarning = false; // VGL_KL

    // --- MS_608h platform/ID + temps/consumption ---
    MercedesVehicleSeries mercedesVehicleSeries = MercedesVehicleSeries::UNKNOWN;
    MercedesEngineCode    mercedesEngineCode    = MercedesEngineCode::UNKNOWN;

    uint8_t  mercedesVehicleSeriesRaw = 0;  // FCOD_BR raw
    uint8_t  mercedesEngineCodeRaw    = 0;  // FCOD_MOT raw

    uint16_t mercedesFuelConsumption  = 0;  // VB
    uint8_t  mercedesMaxSpeed         = 0;  // V_MAX_FIX
    uint8_t  mercedesIntakeAirTemp    = 0;  // T_LUFT
    uint8_t  mercedesCoolantTemp      = 0;  // T_MOT

    // --- Global CAN status ---
    bool     mercedesCanEnabled = false;
    uint32_t mercedesLastRxTime = 0;

    // --- NOUVEAUX CHAMPS pour l'arbitrage ---
    float  mercedesTorqueArbFactor = 1.0f;  // Facteur arbitrage (0..1)
    bool   mercedesShiftActive = false;     // Shift en cours (SCHALT)
    uint8_t  mercedesPrndl = '?';             // Position levier déduite

    // --- Transmission (GS/EWM/FDR) ---
    uint8_t  mercedesTargetGear = 0;   // GS_218h
    uint8_t  mercedesActualGear = 0;   // GS_218h

    uint8_t  mercedesTransmissionMode = 0;     // EWM_230h: 0=Normal, 1=Sport, 2=Manual (exemple)
    bool     mercedesKickdownStatus   = false; // EWM_230h
    bool     mercedesTransmissionOk   = false; // flag générique si utile

    uint8_t  mercedesTransmissionTemp = 0;     // FDR_1A8h (°C)
    bool     mercedesTorqueConverterLocked = false; // FDR_1A8h

    // Vitesses boîte (GS_338h)
    uint16_t mercedesTransmissionInputRpm  = 0; // input shaft
    uint16_t mercedesTransmissionOutputRpm = 0; // output shaft
    uint16_t mercedesTurbineRpm            = 0; // turbine
    float    mercedesTorqueConverterSlip   = 0.0f; // turbine/engine ratio

    // Ratio courant (FDR_1A0h)
    float    mercedesCurrentGearRatio = 0.0f;

    // Optionnel : couple calculé par la boîte si tu l’assignes quelque part
    uint16_t mercedesTransmissionTorque = 0;

    // --- Wheel speeds (si utilisées) ---
    uint16_t mercedesWheelSpeedFrontLeft  = 0;
    uint16_t mercedesWheelSpeedFrontRight = 0;
    uint16_t mercedesWheelSpeedRearLeft   = 0;
    uint16_t mercedesWheelSpeedRearRight  = 0;

    // --- Vehicle status ---
    bool     mercedesIgnitionOn = false;
    bool     mercedesBrakePedal = false;
    uint8_t  mercedesEngineType = 0;
#endif // EFI_CAN_SUPPORT
};

EngineState* getEngineState();
bool getClutchDownState();
bool getBrakePedalState();
