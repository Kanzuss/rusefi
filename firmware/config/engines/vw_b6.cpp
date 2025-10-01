/*
 * @file vw_b6.cpp
 *
 * @date Dec 26, 2019
 * @author Andrey Belomutskiy, (c) 2012-2020
 */
#include "pch.h"
#include "vw_b6.h"
#include "table_helper.h"
#include "electronic_throttle.h"
#include "mre_meta.h"
#include "defaults.h"
#include "proteus_meta.h"
#if HW_MICRO_RUSEFI || HW_PROTEUS
static inline void commonPassatB6() {
	setCrankOperationMode();
	engineConfiguration->trigger.type = trigger_type_e::TT_TOOTHED_WHEEL_60_2;
	engineConfiguration->vvtMode[0] = VVT_BOSCH_QUICK_START;
	engineConfiguration->map.sensor.type = MT_BOSCH_2_5;

    engineConfiguration->globalTriggerAngleOffset = 90;

	engineConfiguration->idlePidRpmDeadZone = 500;
	engineConfiguration->idleMode = idle_mode_e::IM_AUTO;
	setInline4();
	engineConfiguration->disableEtbWhenEngineStopped = true;
	for (int i = 4; i < MAX_CYLINDER_COUNT;i++) {
		engineConfiguration->injectionPins[i] = Gpio::Unassigned;
		engineConfiguration->ignitionPins[i] = Gpio::Unassigned;
	}
	engineConfiguration->injector.flow = 1214;
	setGDIFueling();
	strcpy(engineConfiguration->engineMake, ENGINE_MAKE_VAG);
	strcpy(engineConfiguration->engineCode, "BPY");
	strcpy(engineConfiguration->vehicleName, "test");
	setPPSCalibration(0.36, 2.13, 0.73, 4.30);
	engineConfiguration->invertCamVVTSignal = true;
	/**
	 * PSS-140
	 */
	engineConfiguration->highPressureFuel.v1 = 0.5; /* volts */;
	engineConfiguration->highPressureFuel.value1 = 0;
	engineConfiguration->highPressureFuel.v2 = 4.5; /* volts */;
	engineConfiguration->highPressureFuel.value2 = BAR2KPA(140);
	engineConfiguration->lowPressureFuel.v1 = 0.5; /* volts */;
	engineConfiguration->lowPressureFuel.value1 = PSI2KPA(0);
	engineConfiguration->lowPressureFuel.v2 = 4.5; /* volts */;
	engineConfiguration->lowPressureFuel.value2 = PSI2KPA(200);
	gppwm_channel *lowPressureFuelPumpControl = &engineConfiguration->gppwm[1];
	strcpy(engineConfiguration->gpPwmNote[1], "LPFP");
	lowPressureFuelPumpControl->pwmFrequency = 20;
	lowPressureFuelPumpControl->loadAxis = GPPWM_FuelLoad;
	lowPressureFuelPumpControl->dutyIfError = 50;
	setTable(lowPressureFuelPumpControl->table, (uint8_t)50);
	gppwm_channel *coolantControl = &engineConfiguration->gppwm[0];
	strcpy(engineConfiguration->gpPwmNote[0], "Rad Fan");
	coolantControl->loadAxis = GPPWM_Clt;
	coolantControl->pwmFrequency = 25;
	coolantControl->loadAxis = GPPWM_FuelLoad;
	int value = 100 - 10;
	coolantControl->dutyIfError = value;
	setTable(coolantControl->table, (uint8_t)value);
	/*
    for (int load = 0; load < GPPWM_LOAD_COUNT; load++) {
		for (int r = 0; r < GPPWM_RPM_COUNT; r++) {
			engineConfiguration->gppwm[0].table[load][r] = value;
		}
	}
*/
	setTable(config->veTable, 55);
#if EFI_ELECTRONIC_THROTTLE_BODY
	setBoschVAGETB();
#endif //EFI_ELECTRONIC_THROTTLE_BODY
	engineConfiguration->vvtOffsets[0] = 180;
	engineConfiguration->injector.flow = 1200;
	engineConfiguration->idle.solenoidPin = Gpio::Unassigned;
	engineConfiguration->fanPin = Gpio::Unassigned;
}
#endif // HW_MICRO_RUSEFI || HW_PROTEUS
// MAF signal frequency after hardware divider x16, Hz
static const float hardCodedFreqBins[] = {139,
		152,
		180,
		217,
		280,
		300,
		365};

static const float hardCodedGperSValues[] {
		3.58,
		4.5,
		6.7,
		11,
		22,
		25,
		40
};
/**
 * set engine_type 39
 */
void setProteusVwPassatB6() {
#if HW_PROTEUS
	static_assert(sizeof(hardCodedFreqBins) == sizeof(hardCodedGperSValues));
#if SCRIPT_CURVE_16 == 16
	{
		size_t mi = 0;
		for (; mi < efi::size(hardCodedFreqBins); mi++) {
			config->scriptCurve1Bins[mi] = hardCodedFreqBins[mi];
			config->scriptCurve1[mi] = hardCodedGperSValues[mi];
		}

		for (; mi < SCRIPT_CURVE_16; mi++) {
			config->scriptCurve1Bins[mi] = 3650 + mi;
			config->scriptCurve1[mi] = 4000;
		}
	}
	strcpy(engineConfiguration->scriptCurveName[0], "MAFcurve");
#endif
	commonPassatB6();
	engineConfiguration->triggerInputPins[0] = PROTEUS_VR_1;
	engineConfiguration->camInputs[0] = PROTEUS_DIGITAL_2;
	engineConfiguration->auxSpeedSensorInputPin[0] = PROTEUS_DIGITAL_5;
	engineConfiguration->lowPressureFuel.hwChannel = PROTEUS_IN_ANALOG_VOLT_5;
	engineConfiguration->highPressureFuel.hwChannel = PROTEUS_IN_ANALOG_VOLT_4;
	gppwm_channel *coolantControl = &engineConfiguration->gppwm[0];
	coolantControl->pin = Gpio::PROTEUS_LS_5;
	engineConfiguration->mainRelayPin = Gpio::PROTEUS_LS_6;
	gppwm_channel *lowPressureFuelPumpControl = &engineConfiguration->gppwm[1];
	lowPressureFuelPumpControl->pin = Gpio::PROTEUS_LS_7;
	engineConfiguration->vvtPins[0] = Gpio::PROTEUS_LS_9;
	engineConfiguration->hpfpValvePin = Gpio::PROTEUS_LS_15;
    setProteusEtbIO();
#if EFI_PROD_CODE
    #include "vw_b6.lua"
#endif
#endif // HW_PROTEUS
}
/**
 * set engine_type 62
 * VW_B6
 * has to be microRusEFI 0.5.2
 */
void setMreVwPassatB6() {
#if HW_MICRO_RUSEFI
	commonPassatB6();
	engineConfiguration->tps1_2AdcChannel = MRE_IN_ANALOG_VOLT_9;
	setPPSInputs(MRE_IN_ANALOG_VOLT_3, MRE_IN_ANALOG_VOLT_8);
	engineConfiguration->highPressureFuel.hwChannel = MRE_IN_ANALOG_VOLT_2;
	engineConfiguration->lowPressureFuel.hwChannel = EFI_ADC_12;
	engineConfiguration->isSdCardEnabled = false;
	engineConfiguration->mc33816spiDevice = SPI_DEVICE_3;
	engineConfiguration->spi3mosiPin = Gpio::C12;
	engineConfiguration->spi3misoPin = Gpio::C11;
	engineConfiguration->spi3sckPin = Gpio::C10;
	engineConfiguration->sdCardCsPin = Gpio::Unassigned;
	engineConfiguration->is_enabled_spi_3 = true;
	engineConfiguration->mc33816_cs = Gpio::B8;
	engineConfiguration->mc33816_rstb = Gpio::A15;
	engineConfiguration->mc33816_driven = Gpio::B9;
	engineConfiguration->mc33816_flag0 = Gpio::C13;
	engineConfiguration->injectionPins[0] = Gpio::E6;
	engineConfiguration->injectionPins[1] = Gpio::E5;
	engineConfiguration->injectionPins[2] = Gpio::B7;
	engineConfiguration->injectionPins[3] = Gpio::E0;
	gppwm_channel *lowPressureFuelPumpControl = &engineConfiguration->gppwm[1];
	lowPressureFuelPumpControl->pin = MRE_INJ_4;
	gppwm_channel *coolantControl = &engineConfiguration->gppwm[0];
	coolantControl->pin = MRE_LS_2;
	// "7 - Lowside 1"
	//engineConfiguration->hpfpValvePin = MRE_LS_1;
	engineConfiguration->hpfpValvePin = Gpio::B10; // AUX J13
#endif /* HW_MICRO_RUSEFI */
}
