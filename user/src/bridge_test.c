/* The former reset-to-energized square-wave test is retired. The BRIDGE_TEST
 * build now uses the regular application with foc_start() compiled out; only
 * passive ADC and UART diagnostics are available. This compatibility entry
 * is kept inert for projects which still link the original module. */
#include "bridge_test.h"

void bridge_test_run(void)
{
    /* Deliberately does not initialize, arm or drive any PWM output. */
}
