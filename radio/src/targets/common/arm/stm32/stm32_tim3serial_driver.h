/*
 * Copyright (C) EdgeTX
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#pragma once

// Receive SBUS on the MT12 trainer jack (PC8 / TIM3_CH3).
// Inverted reception expects the signal at PC8 to idle low.
void stm32_tim3serial_start(bool inverted);
void stm32_tim3serial_stop();

// Called by the shared TIM3 handler. Returns true when this driver owns TIM3.
bool stm32_tim3serial_irq();
