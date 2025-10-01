// mercedes_types.h

#pragma once

#include <cstdint>
#include "transmission_types.h"

// Mercedes Vehicle Series (FCOD_BR)
enum class MercedesVehicleSeries : uint8_t {
    BR221 = 0,      // BR 221 or BR 140
    BR129 = 1,      // BR 129
    BR210 = 2,      // BR 210 or BR 212
    BR202 = 3,      // BR 202 or BR 204
    BR220 = 4,      // BR 220
    BR170 = 5,      // BR 170
    BR203 = 6,      // BR 203
    BR168 = 7,      // BR 168
    BR163 = 8,      // BR 163
    BR208 = 9,      // BR 208
    BR463 = 10,     // BR 463
    BR215 = 11,     // BR 215
    BR230 = 12,     // BR 230
    BR211 = 13,     // BR 211
    BR209 = 14,     // BR 209
    BR461 = 15,     // BR 461
    BR240 = 16,     // BR 240
    BR251 = 17,     // BR 251
    BR171 = 18,     // BR 171
    BR164 = 19,     // BR 164
    BR169 = 20,     // BR 169 or BR 245
    BR199 = 21,     // BR 199
    BR216 = 22,     // BR 216
    BR219 = 23,     // BR 219
    BR454 = 24,     // BR 454 (Z-CAR)
    NCV2 = 25,      // NCV2
    VITO = 26,      // V-Class / Vito
    SPRINTER = 27,  // Sprinter
    NCV3 = 28,      // NCV3
    NCV1 = 29,      // NCV1
    REST = 30,      // All other BR
    SNV = 31,       // Signal not available
    UNKNOWN = 32    // Unknown/Invalid
};

// Mercedes Engine Codes (FCOD_MOT)
enum class MercedesEngineCode : uint8_t {
    M272E35 = 0,
    M271E18ML105 = 1,
    M271E18ML120 = 2,
    M112E37 = 3,
    M272E25 = 4,
    M272E30 = 5,
    M112E28 = 7,
    M112E32 = 8,
    M273E46 = 10,
    M273E55 = 11,
    M112E26 = 12,
    M113E43 = 13,
    M113E50 = 14,      // Your specific engine
    M271E18ML140 = 18,
    M271DE18ML105 = 19,
    M271DE18ML125 = 20,
    M111E_E23ML = 22,
    M111E_E20 = 23,
    M111E_E20ML = 24,
    M112E32_140 = 25,
    M266E20ATL = 26,
    M266E15 = 27,
    M266E17 = 28,
    M266E20 = 29,
    M275E55 = 30,
    M137E58 = 31,
    OM640DE20LA60 = 32,
    OM640DE20LA80 = 34,
    OM642DE30LA160 = 35,
    OM640DE20LA100 = 36,
    OM613DE32LA = 37,
    OM628DE40LA = 39,
    OM642DE30LA140 = 40,
    OM612DE27LA = 43,
    OM611DE22LA100 = 44,
    OM611DE22LA85 = 45,
    OM611DE22LA75 = 46,
    M134E11 = 64,
    M135E13 = 65,
    M135E15 = 66,
    M135E15ATL = 67,
    M272DE25 = 68,
    M272DE30 = 69,
    M272DE35 = 70,
    M273DE46 = 71,
    M273DE55 = 72,
    M271E18MLATTR115 = 79,
    M271E18MLATTR141 = 80,
    OM629DE40LA = 96,
    OM642DE30LARED140 = 99,
    UNKNOWN = 255
};

// Utility functions
const char* getMercedesVehicleSeriesName(MercedesVehicleSeries series);
const char* getMercedesEngineCodeName(MercedesEngineCode engineCode);
MercedesVehicleSeries getMercedesVehicleSeriesFromCode(uint8_t code);
MercedesEngineCode getMercedesEngineCodeFromValue(uint8_t code); ;