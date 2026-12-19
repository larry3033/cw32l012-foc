/**
 * @file    main.c
 * @brief   CW32L012 sensorless FOC ESC for the "FOC TEST" board.
 *
 * Hardware:
 *   - CW32L012C8U6 @ 96 MHz
 *   - EG3033 3-phase P/N gate driver
 *   - NCE30D2519K complementary MOSFETs
 *   - 20 mOhm low-side shunts on A and B, reconstructed C
 *   - Internal OPA1/OPA2 as x10 current-sense amplifiers
 *
 * Safety:
 *   APP_AUTO_START is 0 by default. Send "start" over UART1, or build with
 *   -DAPP_AUTO_START=1 only after the current-sense path has been verified.
 *   Test with a current-limited supply, no propeller, and the motor clamped.
 *
 * Debug/UART:
 *   SWD stays on PA13/PA14 (H1) and the console uses UART1 on PB11/PB12 (H3),
 *   so both are usable at the same time and no SWD recovery window is needed. */

#include "main.h"
#include <stdlib.h>
#include <string.h>

static uint32_t s_boot_ms;
static uint32_t s_last_telem_ms;
static uint32_t s_last_led_ms;
static uint32_t s_last_zero_ms;
static uint8_t  s_auto_started;
static uint8_t  s_led_on;
static char     s_line[40];
static uint8_t  s_line_len;

/* SWD debug hook: write 1 to start the FOC state machine. */
volatile uint8_t g_start_request;

/* -------------------------------------------------------------------------- */
/* Commands                                                                   */
/* -------------------------------------------------------------------------- */

static void app_print_help(void)
{
    uart_puts("\r\nCommands:\r\n");
    uart_puts("  start | stop | clear | status | probe\r\n");
    uart_puts("  speed <rpm>   set target (mechanical RPM; 0 coasts)\r\n");
    uart_puts("  + / -         target +/- 100 RPM\r\n");
    uart_puts("  help\r\n\r\n");
}

static void app_print_status(void)
{
    foc_telemetry_t t;

    foc_get_telemetry(&t);
    uart_printf("st=%u flt=%u trip=%u eos/ms=%u ok=%u rpm=%d vbus=%umV ia=%dmA ib=%dmA "
                "id=%dmA iq=%dmA idref=%dmA iqref=%dmA\r\n",
                (unsigned)t.state,
                (unsigned)t.fault,
                (unsigned)t.board_trip,
                (unsigned)t.adc_eos_per_ms,
                (unsigned)t.observer_ok,
                (int)t.rpm,
                (unsigned)(t.vbus * 1000.0f),
                (int)(t.ia * 1000.0f),
                (int)(t.ib * 1000.0f),
                (int)(t.id * 1000.0f),
                (int)(t.iq * 1000.0f),
                (int)(t.id_ref * 1000.0f),
                (int)(t.iq_ref * 1000.0f));
}

static void app_exec_line(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    if (strcmp(line, "start") == 0)
    {
        if (foc_get_fault() != FOC_FAULT_NONE)
        {
            uart_puts("fault latched: send 'clear' first\r\n");
            return;
        }
        uart_puts(foc_start() ? "start\r\n" :
                  "start refused: check status, ADC, VBUS and target speed\r\n");
    }
    else if (strcmp(line, "stop") == 0)
    {
        foc_stop();
        uart_puts("stop\r\n");
    }
    else if (strcmp(line, "clear") == 0)
    {
        uart_puts(foc_clear_fault() ? "fault clear\r\n" :
                  "clear refused: check ADC/VBUS; permanent trips require reset\r\n");
    }
    else if (strcmp(line, "status") == 0)
    {
        app_print_status();
    }
    else if (strcmp(line, "probe") == 0)
    {
        if (foc_probe())
        {
            uart_printf("probe (PWM off) ia=%dmA ib=%dmA raw=%u/%u\r\n",
                        (int)(g_probe_ia * 1000.0f),
                        (int)(g_probe_ib * 1000.0f),
                        (unsigned)g_probe_raw_a, (unsigned)g_probe_raw_b);
        }
        else
        {
            uart_puts("probe refused: PWM must be off and ADC must be fresh\r\n");
        }
    }
    else if (strcmp(line, "help") == 0)
    {
        app_print_help();
    }
    else if (strncmp(line, "speed ", 6) == 0)
    {
        int rpm = atoi(line + 6);
        if (rpm < 0) rpm = 0;
        if (rpm > 5000) rpm = 5000;
        foc_set_target_rpm((float)rpm);
        uart_printf("target=%d rpm\r\n", (int)foc_get_target_rpm());
    }
    else if (strcmp(line, "+") == 0)
    {
        float rpm = foc_get_target_rpm() + 100.0f;
        if (rpm > 5000.0f) rpm = 5000.0f;
        foc_set_target_rpm(rpm);
        uart_printf("target=%d rpm\r\n", (int)foc_get_target_rpm());
    }
    else if (strcmp(line, "-") == 0)
    {
        float rpm = foc_get_target_rpm() - 100.0f;
        if (rpm < 0.0f) rpm = 0.0f;
        foc_set_target_rpm(rpm);
        uart_printf("target=%d rpm\r\n", (int)foc_get_target_rpm());
    }
    else
    {
        uart_puts("unknown command, 'help' for list\r\n");
    }
}

/* -------------------------------------------------------------------------- */
/* LED                                                                        */
/* -------------------------------------------------------------------------- */

static void app_led_task(void)
{
    uint32_t now = board_millis();
    uint32_t period;
    uint8_t state = foc_get_state();

    if (foc_get_fault() != FOC_FAULT_NONE)
    {
        period = 100u;
    }
    else if (state == FOC_STATE_RUN)
    {
        if (!s_led_on)
        {
            board_led_write(1);
            s_led_on = 1;
        }
        return;
    }
    else if (state == FOC_STATE_IDLE)
    {
        period = 500u;
    }
    else
    {
        period = 100u;
    }

    if ((now - s_last_led_ms) >= period)
    {
        s_last_led_ms = now;
        s_led_on = !s_led_on;
        board_led_write(s_led_on);
    }
}

/* -------------------------------------------------------------------------- */
/* Main                                                                       */
/* -------------------------------------------------------------------------- */

int main(void)
{
    foc_telemetry_t t;
    int c;

    board_clock_init();
    board_gpio_init();
    board_opamp_init();
    board_adc_init();
    board_pwm_init();
    foc_init();

    board_led_write(0);
    s_boot_ms = board_millis();
    s_last_telem_ms = s_boot_ms;
    s_last_led_ms = s_boot_ms;
    s_last_zero_ms = s_boot_ms;
    s_line_len = 0;

    /* UART1 is routed to PB11/PB12 (H3), so it can be enabled immediately
     * without disturbing the SWD pins on H1. */
    uart_init(APP_UART_BAUD);
    uart_puts("\r\n\r\nCW32L012 sensorless FOC ESC\r\n");
    uart_puts("board: cw32minifoc / FOC TEST\r\n");
#ifdef BRIDGE_TEST
    uart_puts("Passive ADC diagnostic: PWM arm disabled\r\n");
#elif HFI_ENABLE
    uart_printf("PWM %u Hz, FOC %u Hz, HFI %u Hz + flux observer (experimental)\r\n",
                (unsigned)PWM_FREQUENCY_HZ,
                (unsigned)FOC_FREQUENCY_HZ,
                (unsigned)HFI_FREQUENCY_HZ);
#else
    uart_printf("PWM %u Hz, FOC %u Hz, I/f + flux observer\r\n",
                (unsigned)PWM_FREQUENCY_HZ,
                (unsigned)FOC_FREQUENCY_HZ);
#endif
    app_print_help();

    while (1)
    {
        foc_poll_fault();

        /* The current-sense zero drifts slowly after the boot calibration.
         * Refresh it while the bridge is off (and before every start, which
         * foc_start() does itself). */
        if ((foc_get_state() == FOC_STATE_IDLE) &&
            (foc_get_fault() == FOC_FAULT_NONE) &&
            ((board_millis() - s_last_zero_ms) >= 2000u))
        {
            s_last_zero_ms = board_millis();
            (void)foc_rezero();
        }

        /* UART command line */
        while ((c = uart_getc()) >= 0)
        {
            if ((c == '\r') || (c == '\n'))
            {
                s_line[s_line_len] = '\0';
                if (s_line_len > 0u)
                {
                    app_exec_line(s_line);
                }
                s_line_len = 0;
            }
            else if (s_line_len < (sizeof(s_line) - 1u))
            {
                s_line[s_line_len++] = (char)c;
            }
        }

        /* SWD-triggered current-sense probe: write g_probe_request = 1. */
        if (g_probe_request)
        {
            g_probe_request = 0;
            foc_probe();
        }

        /* SWD-triggered FOC start: write g_start_request = 1. */
        if (g_start_request)
        {
            g_start_request = 0;
            (void)foc_start();
        }

        /* Automatic start only when the bus voltage is healthy. */
        if ((APP_AUTO_START != 0) && (s_auto_started == 0u) &&
            ((board_millis() - s_boot_ms) >= APP_AUTO_START_DELAY_MS))
        {
            if (foc_start())
            {
                s_auto_started = 1;
                uart_puts("auto start\r\n");
            }
        }

        /* Telemetry */
        if ((board_millis() - s_last_telem_ms) >= APP_TELEMETRY_MS)
        {
            s_last_telem_ms = board_millis();
            foc_get_telemetry(&t);
            uart_printf("st=%u flt=%u trip=%u eos/ms=%u ok=%u rpm=%d vbus=%umV "
                        "ia=%dmA ib=%dmA id=%dmA iq=%dmA hfi=%uuA psi=%uuWb\r\n",
                        (unsigned)t.state,
                        (unsigned)t.fault,
                        (unsigned)t.board_trip,
                        (unsigned)t.adc_eos_per_ms,
                        (unsigned)t.observer_ok,
                        (int)t.rpm,
                        (unsigned)(t.vbus * 1000.0f),
                        (int)(t.ia * 1000.0f),
                        (int)(t.ib * 1000.0f),
                        (int)(t.id * 1000.0f),
                        (int)(t.iq * 1000.0f),
                        (unsigned)(t.hfi_conf * 1000000.0f),
                        (unsigned)(t.flux_mag * 1000000.0f));
        }

        app_led_task();
    }
}

/* Required because the firmware library enables USE_FULL_ASSERT. */
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    __disable_irq();
    board_pwm_enable(DISABLE);
    while (1)
    {
    }
}
