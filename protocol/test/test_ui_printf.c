#include "lvgl.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    char actual[160];
    char expected[160];
    lv_snprintf(actual, sizeof(actual), "%.1f V", 1.5);
    printf("Threshold after decrement: %s\n", actual);
    fflush(stdout);
    assert(strcmp(actual, "1.5 V") == 0);
    for (int tenths = -50; tenths <= 50; ++tenths) {
        snprintf(expected, sizeof(expected), "%.1f V", tenths / 10.0);
        lv_snprintf(actual, sizeof(actual), "%.1f V", tenths / 10.0);
        assert(strcmp(actual, expected) == 0);
    }
    lv_snprintf(actual, sizeof(actual),
                "CH%d: %s, duty %.1f%%, rising %u, falling %u",
                0, "1000.0 Hz", 50.0, 400u, 400u);
    assert(strcmp(actual,
           "CH0: 1000.0 Hz, duty 50.0%, rising 400, falling 400") == 0);
    lv_snprintf(actual, sizeof(actual), "%.1f V", -0.1);
    assert(strcmp(actual, "-0.1 V") == 0);
    puts("LVGL printf: all 101 threshold values and measurement formatting passed");
    return 0;
}
