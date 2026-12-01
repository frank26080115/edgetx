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

#include "stm32_tim3serial_driver.h"

#include "hal.h"
#include "hal/gpio.h"
#include "sbus.h"
#include "stm32_gpio.h"
#include "stm32_timer.h"

namespace {
constexpr uint32_t timerHz = 2000000;  // 0.5 us per tick
constexpr uint16_t bitTicks = timerHz / SBUS_BAUDRATE;
constexpr uint16_t characterBits = 12;  // Start, 8 data, even parity, 2 stop
constexpr uint16_t characterTicks = characterBits * bitTicks;
constexpr uint16_t idleTicks = characterTicks + 1;  // Just over 120 us
constexpr uint16_t maxBurstTicks = 2 * SBUS_FRAME_SIZE * characterTicks;
constexpr uint16_t bufferSize = 512;
constexpr uint16_t bufferMask = bufferSize - 1;

static_assert(TRAINER_TIMER_FREQ % timerHz == 0);
static_assert(TRAINER_IN_TIMER_Channel == LL_TIM_CHANNEL_CH3);

// The LCD owns DMA1 Stream 7, the only DMA request for TIM3_CH3. The
// capture IRQ drains CCR3 into the ring without having to time the edges
// in software. CH1 compares against the next idle deadline.
uint16_t edgeTimestamps[bufferSize];
uint16_t writeIndex;
uint16_t burstStart;
uint16_t edgeCount;
uint16_t lastEdge;
bool burstPending;
bool discardBurst;
bool inverted;
volatile bool active;

uint16_t elapsed(uint16_t now, uint16_t then)
{
  return uint16_t(now - then);
}

bool lineIsIdle()
{
  const bool high = gpio_read(TRAINER_IN_GPIO) != 0;
  return high != inverted;
}

void resetBurst()
{
  burstPending = false;
  discardBurst = false;
  edgeCount = 0;
}

// Resync at each start bit and sample at the center of each bit. The first
// edge went from idle to start, so subsequent timestamps alternate levels
// regardless of the configured physical polarity.
bool decodeBurst(uint8_t (&frame)[SBUS_FRAME_SIZE])
{
  const uint16_t origin = edgeTimestamps[burstStart];
  uint16_t edge = 0;
  uint16_t nextEdge = 0;
  bool high = true;

  for (uint8_t& byte : frame) {
    if (edge == edgeCount) return false;

    uint16_t sample = nextEdge + bitTicks / 2;
    uint16_t word = 0;
    for (unsigned bit = 0; bit < characterBits; ++bit) {
      while (nextEdge <= sample) {
        high = !high;
        ++edge;
        if (edge == edgeCount) {
          nextEdge = UINT16_MAX;
        } else {
          nextEdge = elapsed(edgeTimestamps[(burstStart + edge) & bufferMask],
                             origin);
        }
      }
      word |= uint16_t(high) << bit;
      sample += bitTicks;
    }

    constexpr uint16_t startAndStopMask = 0b110000000001;
    constexpr uint16_t stopBits = 0b110000000000;
    if ((word & startAndStopMask) != stopBits ||
        __builtin_parity((word >> 1) & 0x1FF)) {
      return false;
    }
    byte = uint8_t(word >> 1);
  }

  return edge == edgeCount;
}

void recordEdge(uint16_t timestamp, bool overcapture)
{
  if (!burstPending || elapsed(timestamp, lastEdge) >= idleTicks) {
    // If an IRQ was delayed past the idle gap, the new edge belongs to a
    // different burst. Start over without mixing the two frames.
    burstStart = writeIndex;
    edgeCount = 0;
    discardBurst = lineIsIdle();  // The first edge must be a start bit.
    burstPending = true;
  }
  if (overcapture || edgeCount == bufferSize ||
      (edgeCount && elapsed(timestamp, edgeTimestamps[burstStart]) >= maxBurstTicks)) {
    discardBurst = true;
  }
  if (!discardBurst) {
    edgeTimestamps[writeIndex] = timestamp;
    writeIndex = (writeIndex + 1) & bufferMask;
    ++edgeCount;
  }

  lastEdge = timestamp;
  LL_TIM_ClearFlag_CC1(TRAINER_TIMER);
  LL_TIM_OC_SetCompareCH1(TRAINER_TIMER, uint16_t(lastEdge + idleTicks));
  LL_TIM_EnableIT_CC1(TRAINER_TIMER);
}
}  // namespace

void stm32_tim3serial_start(bool invert)
{
  inverted = invert;
  writeIndex = 0;
  resetBurst();

  stm32_timer_enable_clock(TRAINER_TIMER);
  LL_TIM_DeInit(TRAINER_TIMER);
  LL_TIM_InitTypeDef timerInit;
  LL_TIM_StructInit(&timerInit);
  timerInit.Prescaler = __LL_TIM_CALC_PSC(TRAINER_TIMER_FREQ, timerHz);
  timerInit.Autoreload = UINT16_MAX;
  LL_TIM_Init(TRAINER_TIMER, &timerInit);

  const auto inputMode = inverted ? GPIO_IN_PD : GPIO_IN_PU;
  gpio_init(TRAINER_IN_GPIO, inputMode, GPIO_PIN_SPEED_MEDIUM);
  gpio_set_af(TRAINER_IN_GPIO, TRAINER_GPIO_AF);

  LL_TIM_IC_InitTypeDef captureInit;
  LL_TIM_IC_StructInit(&captureInit);
  captureInit.ICPolarity = LL_TIM_IC_POLARITY_BOTHEDGE;
  captureInit.ICActiveInput = LL_TIM_ACTIVEINPUT_DIRECTTI;
  captureInit.ICFilter = LL_TIM_IC_FILTER_FDIV1_N8;
  LL_TIM_IC_Init(TRAINER_TIMER, TRAINER_IN_TIMER_Channel, &captureInit);
  LL_TIM_ClearFlag_CC3(TRAINER_TIMER);
  LL_TIM_ClearFlag_CC3OVR(TRAINER_TIMER);
  NVIC_ClearPendingIRQ(TRAINER_TIMER_IRQn);
  NVIC_SetPriority(TRAINER_TIMER_IRQn, 4);

  active = true;
  LL_TIM_EnableCounter(TRAINER_TIMER);
  LL_TIM_CC_EnableChannel(TRAINER_TIMER, TRAINER_IN_TIMER_Channel);
  LL_TIM_EnableIT_CC3(TRAINER_TIMER);
  NVIC_EnableIRQ(TRAINER_TIMER_IRQn);
}

void stm32_tim3serial_stop()
{
  NVIC_DisableIRQ(TRAINER_TIMER_IRQn);
  LL_TIM_DeInit(TRAINER_TIMER);
  NVIC_ClearPendingIRQ(TRAINER_TIMER_IRQn);
  stm32_timer_disable_clock(TRAINER_TIMER);
  gpio_init(TRAINER_IN_GPIO, GPIO_IN, GPIO_PIN_SPEED_MEDIUM);
  active = false;
}

bool stm32_tim3serial_irq()
{
  if (!active) return false;

  LL_TIM_ClearFlag_CC1(TRAINER_TIMER);
  if (LL_TIM_IsActiveFlag_CC3(TRAINER_TIMER)) {
    // Reading CCR3 acknowledges CC3IF. CC3OF independently reports that
    // an unread timestamp was overwritten, invalidating the burst.
    const uint16_t timestamp = LL_TIM_IC_GetCaptureCH3(TRAINER_TIMER);
    const bool overcapture = LL_TIM_IsActiveFlag_CC3OVR(TRAINER_TIMER);
    if (overcapture) LL_TIM_ClearFlag_CC3OVR(TRAINER_TIMER);
    recordEdge(timestamp, overcapture);
  }

  // A pending edge takes precedence over the idle deadline. Check the
  // counter as well in case the compare was armed after its deadline.
  if (!LL_TIM_IsActiveFlag_CC3(TRAINER_TIMER) && burstPending &&
      elapsed(LL_TIM_GetCounter(TRAINER_TIMER), lastEdge) >= idleTicks) {
    LL_TIM_DisableIT_CC1(TRAINER_TIMER);
    if (!discardBurst && edgeCount && !(edgeCount & 1) && lineIsIdle()) {
      uint8_t frame[SBUS_FRAME_SIZE];
      if (decodeBurst(frame)) sbusProcessTrainerFrame(frame, sizeof(frame));
    }
    resetBurst();
  }
  return true;
}
