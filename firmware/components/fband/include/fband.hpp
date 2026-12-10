// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Dirk Tostmann

#pragma once

#include <cstdint>

namespace culfw32::fband {

// Hardware-Kennung des Frequenzbands, Gegenstueck zu a-culfw MARK433.
// CUL60/CUL61: R20 von IO4 nach GND bestueckt = 433-MHz-Board
// (CONFIG_CULFW32_FBAND433_PIN). R20 = 1k wie auf CUL61; mit 10k ist low
// nicht gesichert (siehe Kconfig-Hilfe). Der Pin wird beim ersten Aufruf
// gelesen, danach gilt der gespeicherte Wert; main ruft frueh im Boot auf.
// Ohne konfigurierten Pin immer false.
bool board_is_433();

// a-culfw checkFrequency() (fband.c): Band einer FREQ2/1/0-Einstellung bei
// 26 MHz Quarz, mit derselben Ganzzahlrechnung. Ueber 500 MHz = 868, sonst
// 433. Davon haengt in a-culfw das `(F-Band: …)` im `V` ab.
bool freq_is_433(uint8_t freq2, uint8_t freq1, uint8_t freq0);

// FREQ2/1/0 = 433,92 MHz, die Werte aus a-culfw cc_factory_reset() fuer die
// 433er-Hardware.
inline constexpr uint8_t kFreq433[3] = {0x10, 0xB0, 0x71};

} // namespace culfw32::fband
