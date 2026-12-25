/* Compile with cc -std=c11 -Wall -Wextra -Werror -I examples/gamepad_ble/main. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "xbox_input.h"

static void check16(const uint8_t *p, unsigned v) { assert(le16(p) == v); }
int main(void) {
    uint8_t input[20] = {0, 20};
    uint8_t output[16];
    assert(translate(input, sizeof input, output));
    check16(output, 32768); check16(output + 2, 32767);
    check16(output + 4, 32768); check16(output + 6, 32767);
    check16(output + 8, 0); check16(output + 10, 0);
    assert(output[12] == 0); check16(output + 13, 0);

    // Test observed 00 14 20 a0 ... button report from live USB capture.
    input[2] = 0x20; input[3] = 0xa0;
    assert(translate(input, 20, output));
    check16(output + 13, 0x0412); // X + Y + Back

    // D-pad up/left maps to hat 8; invalid opposing directions map to null.
    input[2] = 0x05; input[3] = 0;
    assert(translate(input, 20, output));
    assert(output[12] == 8);
    input[2] = 0x03;
    assert(translate(input, 20, output));
    assert(output[12] == 0);

    // Fully deflected axes and trigger end points.
    input[2] = 0; input[4] = 255; input[5] = 128;
    input[6] = 0xff; input[7] = 0x7f; // positive X max
    input[8] = 0; input[9] = 0x80;     // negative Y min; inverted
    input[10] = 0; input[11] = 0x80;  // negative RX min
    input[12] = 0xff; input[13] = 0x7f; // positive RY max; inverted
    assert(translate(input, 20, output));
    check16(output, 65535); check16(output + 2, 65535);
    check16(output + 4, 0); check16(output + 6, 0);
    check16(output + 8, 1023); check16(output + 10, (128u*1023+127)/255);

    // Ignore original-mode 27-byte data, short/empty transfers and bad tags.
    assert(!translate(input, 27, output));
    assert(!translate(input, 14, output));
    assert(!translate(input, 0, output));
    input[1] = 0; assert(!translate(input, 20, output));
    puts("Xbox 360 report translation: all tests passed");
    return 0;
}
