// CPLD test program: generates the counter clock and clear signals,
// to be checked with the logic analyzer. Starts as soon as it is loaded.

#include "pico/stdlib.h"
#include "test_cpld.h"

// CPLD control pins
#define CODER_CLK_CNT_PIN       9       // CPLD counter clock
#define CODER_CLR_CNT_PIN       8       // CPLD counter clear

// Test timing
#define CPLD_TEST_NB_CLK        36      // clock pulses per scan (U3 then U41, 18 positions each)
#define CPLD_TEST_CLK_HIGH_US   1       // clock high time
#define CPLD_TEST_CLK_LOW_US    1       // clock low time
#define CPLD_TEST_CLR_US        1       // clear pulse width
#define CPLD_TEST_GAP_US        10      // pause between the end of a scan and the next clear

void cpld_reset(void)
{
    gpio_put(CODER_CLR_CNT_PIN, 1);
    busy_wait_us_32(CPLD_TEST_CLR_US);
    gpio_put(CODER_CLR_CNT_PIN, 0);
}

void cpld_scan(void)
{
    for (int i = 0; i < CPLD_TEST_NB_CLK; i++) {
        gpio_put(CODER_CLK_CNT_PIN, 1);
        busy_wait_us_32(CPLD_TEST_CLK_HIGH_US);
        gpio_put(CODER_CLK_CNT_PIN, 0);
        busy_wait_us_32(CPLD_TEST_CLK_LOW_US);
    }
}

int main(void)
{
    gpio_init(CODER_CLK_CNT_PIN);
    gpio_set_dir(CODER_CLK_CNT_PIN, GPIO_OUT);
    gpio_put(CODER_CLK_CNT_PIN, 0);
    gpio_init(CODER_CLR_CNT_PIN);
    gpio_set_dir(CODER_CLR_CNT_PIN, GPIO_OUT);
    cpld_reset();                           // reset the CPLD counter to position 0

    while (true) {
        cpld_scan();
        busy_wait_us_32(CPLD_TEST_GAP_US);
        cpld_reset();
    }
}
