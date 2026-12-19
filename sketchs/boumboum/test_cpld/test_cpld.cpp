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

// Status LED
#define LED_PIN                 PICO_DEFAULT_LED_PIN    // on-board LED
#define LED_BLINK_PERIOD_US     1000000 // one blink per second
#define LED_BLINK_ON_US         50000   // LED on time in each period

static uint32_t led_period_start;       // start time of the current blink period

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

void led_update(void)
{
    uint32_t elapsed = time_us_32() - led_period_start;     // unsigned difference: correct across timer wrap
    if (elapsed >= LED_BLINK_PERIOD_US) {
        led_period_start += LED_BLINK_PERIOD_US;
        elapsed -= LED_BLINK_PERIOD_US;
    }
    gpio_put(LED_PIN, elapsed < LED_BLINK_ON_US);
}

int main(void)
{
    stdio_init_all();                       // start USB, so that picotool can reboot the Pico to load a new program
    gpio_init(CODER_CLK_CNT_PIN);
    gpio_set_dir(CODER_CLK_CNT_PIN, GPIO_OUT);
    gpio_put(CODER_CLK_CNT_PIN, 0);
    gpio_init(CODER_CLR_CNT_PIN);
    gpio_set_dir(CODER_CLR_CNT_PIN, GPIO_OUT);
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    led_period_start = time_us_32();
    cpld_reset();                           // reset the CPLD counter to position 0

    while (true) {
        cpld_scan();
        led_update();                       // runs during the gap, outside the clock and clear pulses
        busy_wait_us_32(CPLD_TEST_GAP_US);
        cpld_reset();
    }
}
