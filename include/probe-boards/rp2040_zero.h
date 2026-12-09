/*
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Waveshare RP2040-Zero (and pin-compatible clones): RP2040, 2 MB flash, WS2812 RGB LED on GP16.

#ifndef _PROBE_BOARDS_RP2040_ZERO_H
#define _PROBE_BOARDS_RP2040_ZERO_H

// required to set some paths
pico_board_cmake_set(PICO_PLATFORM, rp2040)

#include "boards/waveshare_rp2040_zero.h"

// --- Definitions for YAPicoprobe

// Base value of sys_clk in MHz.  Must be a multiple of 24MHz
// to support integer divisors of the PIO clock and ADC clock (for sigrok).
// Can be overridden via configuration.
#ifdef OPT_MCU_FORCE_CLOCK_MHZ
    #define PROBE_CPU_CLOCK_MHZ  OPT_MCU_FORCE_CLOCK_MHZ
#else
    #define PROBE_CPU_CLOCK_MHZ  192
#endif
#define PROBE_CPU_CLOCK_MIN_MHZ  (5 * 24)
#define PROBE_CPU_CLOCK_MAX_MHZ  (12 * 24)

// LED config: WS2812 on PIO0 SM1 (SM0 is SWD; sigrok clears PIO1's instruction memory)
#define PROBE_LED_WS2812         PICO_DEFAULT_WS2812_PIN   // 16
#define PROBE_LED_WS2812_PIO     pio0
#define PROBE_LED_WS2812_SM      1
#define PROBE_LED_WS2812_GRB     1                      // 0 for clones with an RGB-order LED
#define PROBE_LED_WS2812_LEVEL   24                     // per-channel brightness 0..255

// PIO config
// SWDIR and SWCLK are PIO side-set pins and must be adjacent (SWCLK = SWDIR + 1).
// SWDIR toggles even when unused, so its pin must be left unconnected.
#define PROBE_PIO                pio0
#define PROBE_PIO_SM             0
#define PROBE_PIO_PIN_OFFSET     11
#define PROBE_PIO_PIN_COUNT      3
#define PROBE_PIO_PIN_SWDIR      (PROBE_PIO_PIN_OFFSET + 0) // 11 (bottom pad), leave unconnected
#define PROBE_PIO_PIN_SWCLK      (PROBE_PIO_PIN_OFFSET + 1) // 12
#define PROBE_PIO_PIN_SWDIO      (PROBE_PIO_PIN_OFFSET + 2) // 13
#define PROBE_PIO_PIN_RESET      14                     // Target reset config

// UART config (UART target -> probe); GP8/GP9 are UART1's TX/RX
#define PROBE_UART_TX            8
#define PROBE_UART_RX            9
#define PROBE_UART_INTERFACE     uart1
#define PROBE_UART_BAUDRATE      115200

// sigrok config
#define SIGROK_PIO               pio1
#define SIGROK_SM                0                      // often hard coded

// Pins: GP0-GP15, GP26-GP29.  GP16 is the WS2812.  sigrok (off by default) uses GP0-GP7 and GP26-GP28,
// clear of UART (GP8/9), SWD (GP11-13) and reset (GP14).
// number of analog channels
#define SR_NUM_A_CHAN            3
// first digital channel port
#define SR_BASE_D_CHAN           0
// number of digital channels
#define SR_NUM_D_CHAN            8
// Storage size of the DMA buffer.  The buffer is split into two halves so that when the first
// buffer fills we can send the trace data serially while the other buffer is DMA'd into.
#define SR_DMA_BUF_SIZE          102000


#endif
