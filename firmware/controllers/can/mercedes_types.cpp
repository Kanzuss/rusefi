// mercedes_types.cpp
#include "pch.h"
#include "mercedes_types.h"

const char* getMercedesVehicleSeriesName(MercedesVehicleSeries series) {
    switch (series) {
        case MercedesVehicleSeries::BR221: return "BR 221/140";
        case MercedesVehicleSeries::BR129: return "BR 129";
        case MercedesVehicleSeries::BR210: return "BR 210/212";
        case MercedesVehicleSeries::BR202: return "BR 202/204";
        case MercedesVehicleSeries::BR220: return "BR 220";
        case MercedesVehicleSeries::BR170: return "BR 170";
        case MercedesVehicleSeries::BR203: return "BR 203";
        case MercedesVehicleSeries::BR168: return "BR 168";
        case MercedesVehicleSeries::BR163: return "BR 163";
        case MercedesVehicleSeries::BR208: return "BR 208";
        case MercedesVehicleSeries::BR463: return "BR 463";
        case MercedesVehicleSeries::BR215: return "BR 215";
        case MercedesVehicleSeries::BR230: return "BR 230";
        case MercedesVehicleSeries::BR211: return "BR 211";
        case MercedesVehicleSeries::BR209: return "BR 209";
        case MercedesVehicleSeries::BR461: return "BR 461";
        case MercedesVehicleSeries::BR240: return "BR 240";
        case MercedesVehicleSeries::BR251: return "BR 251";
        case MercedesVehicleSeries::BR171: return "BR 171";
        case MercedesVehicleSeries::BR164: return "BR 164";
        case MercedesVehicleSeries::BR169: return "BR 169/245";
        case MercedesVehicleSeries::BR199: return "BR 199";
        case MercedesVehicleSeries::BR216: return "BR 216";
        case MercedesVehicleSeries::BR219: return "BR 219";
        case MercedesVehicleSeries::BR454: return "BR 454 (Z-CAR)";
        case MercedesVehicleSeries::NCV2: return "NCV2";
        case MercedesVehicleSeries::VITO: return "V-Class/Vito";
        case MercedesVehicleSeries::SPRINTER: return "Sprinter";
        case MercedesVehicleSeries::NCV3: return "NCV3";
        case MercedesVehicleSeries::NCV1: return "NCV1";
        case MercedesVehicleSeries::REST: return "Other BR";
        case MercedesVehicleSeries::SNV: return "Signal not available";
        default: return "Unknown";
    }
}

const char* getMercedesEngineCodeName(MercedesEngineCode engineCode) {
    switch (engineCode) {
        case MercedesEngineCode::M113E50: return "M113 E50";
        case MercedesEngineCode::M272E35: return "M272 E35";
        case MercedesEngineCode::M271E18ML105: return "M271 E18 ml (105 kW)";
        case MercedesEngineCode::M271E18ML120: return "M271 E18 ml (120 kW)";
        case MercedesEngineCode::M112E37: return "M112 E37";
        case MercedesEngineCode::M272E25: return "M272 E25";
        case MercedesEngineCode::M272E30: return "M272 E30";
        case MercedesEngineCode::M112E28: return "M112 E28";
        case MercedesEngineCode::M112E32: return "M112 E32";
        case MercedesEngineCode::M273E46: return "M273 E46";
        case MercedesEngineCode::M273E55: return "M273 E55";
        case MercedesEngineCode::M112E26: return "M112 E26";
        case MercedesEngineCode::M113E43: return "M113 E43";
        // Add more cases as needed...
        default: return "Unknown engine";
    }
}

MercedesVehicleSeries getMercedesVehicleSeriesFromCode(uint8_t code) {
    if (code <= 30) return static_cast<MercedesVehicleSeries>(code);
    if (code == 31) return MercedesVehicleSeries::SNV;
    return MercedesVehicleSeries::UNKNOWN;
}

MercedesEngineCode getMercedesEngineCodeFromValue(uint8_t code) {
    // Map known engine codes
    switch (code) {
        case 0: return MercedesEngineCode::M272E35;
        case 1: return MercedesEngineCode::M271E18ML105;
        case 2: return MercedesEngineCode::M271E18ML120;
        case 3: return MercedesEngineCode::M112E37;
        case 4: return MercedesEngineCode::M272E25;
        case 5: return MercedesEngineCode::M272E30;
        case 7: return MercedesEngineCode::M112E28;
        case 8: return MercedesEngineCode::M112E32;
        case 10: return MercedesEngineCode::M273E46;
        case 11: return MercedesEngineCode::M273E55;
        case 12: return MercedesEngineCode::M112E26;
        case 13: return MercedesEngineCode::M113E43;
        case 14: return MercedesEngineCode::M113E50;  // Your engine
        // Add more mappings...
        default: return MercedesEngineCode::UNKNOWN;
    }
}