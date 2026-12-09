/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2021 a-pushkin on GitHub
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include <pico/stdlib.h>
#include <stdint.h>
#include <stdio.h>

#ifdef TARGET_BOARD_PICO_W
    #include "pico/cyw43_arch.h"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

#include "picoprobe_config.h"
#include "led.h"

#ifdef PROBE_LED_WS2812
    #include "hardware/clocks.h"
    #include "hardware/pio.h"
    #include "ws2812.pio.h"
#endif



static TaskHandle_t task_led;

static bool           msc_connected;
static bool           dapv1_connected;
static bool           dapv2_connected;
static led_state_t    sigrok_state;
static bool           target_found;
static unsigned       rtt_flash_cnt;
static uint64_t       uart_data_trigger;
static uint64_t       rtt_data_trigger;



#ifdef PROBE_LED_WS2812
    // Colour LED: the blink patterns of led_thread() keep their timing, the colour shows the state.
    // Only the LED task writes the PIO FIFO; interrupts just stamp activity times.
    #define WS2812_ACTIVITY_US   30000

    static bool              ws2812_on;
    static volatile uint32_t ws2812_target_tx_us;   // target -> probe (UART RX / RTT)
    static volatile uint32_t ws2812_target_rx_us;   // probe -> target (UART TX)


    static uint32_t ws2812_rgb(uint8_t r, uint8_t g, uint8_t b)
    {
        const uint32_t l = PROBE_LED_WS2812_LEVEL;

        r = (r * l) / 255;
        g = (g * l) / 255;
        b = (b * l) / 255;
    #if PROBE_LED_WS2812_GRB
        return ((uint32_t)g << 24) | ((uint32_t)r << 16) | ((uint32_t)b << 8);
    #else
        return ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8);
    #endif
    }   // ws2812_rgb


    static uint32_t ws2812_colour(void)
    {
        uint32_t now = time_us_32();

        if (now - ws2812_target_tx_us < WS2812_ACTIVITY_US) {
            return ws2812_rgb(0, 255, 0);                      // green: data from target
        }
        if (now - ws2812_target_rx_us < WS2812_ACTIVITY_US) {
            return ws2812_rgb(0, 255, 255);                    // cyan: data to target
        }
        if ( !ws2812_on) {
            return 0;
        }
        if (sigrok_state == LS_SIGROK_WAIT  ||  sigrok_state == LS_SIGROK_RUNNING) {
            return ws2812_rgb(255, 255, 255);                  // white: sigrok
        }
        if (dapv1_connected  ||  dapv2_connected) {
            return ws2812_rgb(0, 0, 255);                      // blue: debugger connected
        }
        if ( !target_found) {
            return ws2812_rgb(255, 0, 0);                      // red: no target
        }
        if (msc_connected) {
            return ws2812_rgb(255, 0, 255);                    // purple: MSC flashing
        }
        return ws2812_rgb(255, 160, 0);                        // yellow: target found, idle
    }   // ws2812_colour


    static void ws2812_refresh(void)
    {
        static bool     initialized;
        static uint32_t last_sys_hz;
        static uint32_t last_grb = 0xffffffff;
        uint32_t sys_hz = clock_get_hz(clk_sys);
        uint32_t grb = ws2812_colour();

        if ( !initialized) {
            initialized = true;
            pio_sm_claim(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM);
            uint offset = pio_add_program(PROBE_LED_WS2812_PIO, &ws2812_program);
            pio_sm_config c = ws2812_program_get_default_config(offset);

            pio_gpio_init(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812);
            pio_sm_set_consecutive_pindirs(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM, PROBE_LED_WS2812, 1, true);
            sm_config_set_sideset_pins(&c, PROBE_LED_WS2812);
            sm_config_set_out_shift(&c, false, true, 24);
            sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
            pio_sm_init(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM, offset, &c);
            pio_sm_set_enabled(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM, true);
        }

        // sys_clk can change at runtime (f_cpu setting), so the 800 kHz bit rate is recomputed
        if (sys_hz != last_sys_hz) {
            const uint32_t cycles_per_bit = ws2812_T1 + ws2812_T2 + ws2812_T3;
            pio_sm_set_clkdiv(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM, (float)sys_hz / (800000 * cycles_per_bit));
            last_sys_hz = sys_hz;
            last_grb = 0xffffffff;
        }

        if (grb != last_grb  &&  !pio_sm_is_tx_fifo_full(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM)) {
            pio_sm_put(PROBE_LED_WS2812_PIO, PROBE_LED_WS2812_SM, grb);
            last_grb = grb;
        }
    }   // ws2812_refresh
#endif



static void led_delay(uint32_t ms)
{
#ifdef PROBE_LED_WS2812
    // refresh every 10 ms so that UART/RTT activity shows without waiting for the blink pattern
    while (ms > 0) {
        uint32_t step = (ms > 10) ? 10 : ms;
        vTaskDelay(pdMS_TO_TICKS(step));
        ms -= step;
        ws2812_refresh();
    }
#else
    vTaskDelay(pdMS_TO_TICKS(ms));
#endif
}   // led_delay



#ifdef PROBE_LED_TARGET_TX
    static TimerHandle_t  timer_led_tx_off;
    static void          *timer_led_tx_off_id;


    static void led_tx_off(TimerHandle_t xTimer)
    {
        gpio_put(PROBE_LED_TARGET_TX, false);
    }


    static void rx_data_from_target(void)
    {
        static bool initialized;

        if ( !initialized) {
            initialized = true;
            gpio_init(PROBE_LED_TARGET_TX);
            gpio_set_dir(PROBE_LED_TARGET_TX, GPIO_OUT);
        }
        gpio_put(PROBE_LED_TARGET_TX, true);
        xTimerReset(timer_led_tx_off, 10);
    }   // rx_data_from_target


    static void rx_data_from_target_init(void)
    {
        timer_led_tx_off = xTimerCreate("led_tx_off", pdMS_TO_TICKS(5), pdFALSE, timer_led_tx_off_id, led_tx_off);
    }   // rx_data_from_target_init
#elif defined(PROBE_LED_WS2812)
    #define rx_data_from_target()       (ws2812_target_tx_us = time_us_32())
    #define rx_data_from_target_init()
#else
    #define rx_data_from_target()
    #define rx_data_from_target_init()
#endif



#ifdef PROBE_LED_TARGET_RX
    static TimerHandle_t  timer_led_rx_off;
    static void          *timer_led_rx_off_id;


    static void led_rx_off(TimerHandle_t xTimer)
    {
        gpio_put(PROBE_LED_TARGET_RX, false);
    }


    static void tx_data_to_target(void)
    {
        static bool initialized;

        if ( !initialized) {
            initialized = true;
            gpio_init(PROBE_LED_TARGET_RX);
            gpio_set_dir(PROBE_LED_TARGET_RX, GPIO_OUT);
        }
        gpio_put(PROBE_LED_TARGET_RX, true);
        xTimerReset(timer_led_rx_off, 10);
    }   // tx_data_to_target


    static void tx_data_to_target_init(void)
    {
        timer_led_rx_off = xTimerCreate("led_rx_off", pdMS_TO_TICKS(20), pdFALSE, timer_led_rx_off_id, led_rx_off);
    }   // tx_data_to_target_init
#elif defined(PROBE_LED_WS2812)
    #define tx_data_to_target()         (ws2812_target_rx_us = time_us_32())
    #define tx_data_to_target_init()
#else
    #define tx_data_to_target()
    #define tx_data_to_target_init()
#endif



static void led(uint8_t state)
{
#ifdef TARGET_BOARD_PICO_W
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, state);
#elif defined(PROBE_LED_WS2812)
    ws2812_on = state;
    ws2812_refresh();
#elif defined(PROBE_LED)
    static bool initialized;

    if ( !initialized) {
        initialized = true;
        gpio_init(PROBE_LED);
        gpio_set_dir(PROBE_LED, GPIO_OUT);
    }
    gpio_put(PROBE_LED, state);
#endif
}   // led



void led_thread(void *ptr)
{
    for (;;) {
        if (sigrok_state == LS_SIGROK_WAIT) {
            // -> 10Hz negative flashing (flicker)
            led(1);
            led_delay(80);
            led(0);
            led_delay(20);
        }
        else if (sigrok_state == LS_SIGROK_RUNNING) {
            // -> 10Hz flashing
            led(1);
            led_delay(20);
            led(0);
            led_delay(80);
        }
        else if (dapv1_connected) {
            // -> LED on, off for 100ms once per second
            led(0);
            led_delay(100);
            led(1);
            led_delay(900);
        }
        else if (dapv2_connected) {
            // -> LED on, off for 100ms twice per second
            led(0);
            led_delay(100);
            led(1);
            led_delay(100);
            led(0);
            led_delay(100);
            led(1);
            led_delay(700);
        }
        else if ( !target_found) {
            // -> 5Hz blinking
            led(0);
            led_delay(100);
            led(1);
            led_delay(100);
        }
        else if (msc_connected) {
            // -> LED on, off for 100ms thrice per second
            led(0);
            led_delay(100);
            led(1);
            led_delay(100);
            led(0);
            led_delay(100);
            led(1);
            led_delay(100);
            led(0);
            led_delay(100);
            led(1);
            led_delay(500);
        }
        else if (time_us_64() - uart_data_trigger < 5000000) {
            // -> slow flashing
            led(1);
            led_delay(300);
            led(0);
            led_delay(700);
        }
        else {
            // -> LED off, flashes once per second for 20ms if no RTT control block found
            // -> LED off, flashes twice per second for 20ms if RTT control block found
            // -> LED off, flashes thrice per second for 20ms if RTT data received
            unsigned flash_cnt = rtt_flash_cnt;
            if (time_us_64() - rtt_data_trigger < 5000000) {
                flash_cnt = 3;
            }
            for (unsigned u = 0;  u < flash_cnt;  ++u) {
                led(1);
                led_delay(20);
                led(0);
                led_delay(230);
            }
            led(0);
            led_delay(1000 - flash_cnt * 250);
        }
    }
}   // led_thread



/**
 * Set state of LED.
 *
 * \attention
 *    This function is also called form interrupt!
 */
void led_state(led_state_t state)
{
    switch (state) {
        case LS_TARGET_FOUND:
            target_found  = true;
            rtt_flash_cnt = 1;
            break;

        case LS_NO_TARGET:
            target_found  = false;
            break;

        case LS_MSC_CONNECTED:
            msc_connected = true;
            rtt_flash_cnt = 0;
            break;

        case LS_MSC_DISCONNECTED:
            msc_connected = false;
            break;

        case LS_DAPV1_CONNECTED:
            dapv1_connected = true;
            rtt_flash_cnt = 0;
            break;

        case LS_DAPV1_DISCONNECTED:
            dapv1_connected = false;
            break;

        case LS_DAPV2_CONNECTED:
            dapv2_connected = true;
            rtt_flash_cnt = 0;
            break;

        case LS_DAPV2_DISCONNECTED:
            dapv2_connected = false;
            break;

        case LS_RTT_CB_FOUND:
            rtt_flash_cnt = 2;
            break;

        case LS_RTT_RX_DATA:
            rtt_data_trigger = time_us_64();
            rx_data_from_target();
            break;

        case LS_UART_RX_DATA:
            uart_data_trigger = time_us_64();
            rx_data_from_target();
            break;

        case LS_UART_TX_DATA:
            tx_data_to_target();
            break;

        case LS_SIGROK_WAIT:
        case LS_SIGROK_RUNNING:
        case LS_SIGROK_STOPPED:
            sigrok_state = state;
            break;

        default:
            break;
    }
}   // led_state



/**
 * Initialize the LED task.
 */
void led_init(uint32_t task_prio)
{
    picoprobe_debug("led_init()\n");

    led(1);

    rx_data_from_target_init();
    tx_data_to_target_init();

    xTaskCreate(led_thread, "LED", configMINIMAL_STACK_SIZE, NULL, task_prio, &task_led);
}   // led_init
