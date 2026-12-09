/** @file
    Saab car remote (2003 Saab 9-3 era key fob), 433.92 MHz.

    Copyright (C) 2026 Dimme

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.
 */

#include "decoder.h"

/**
Saab car remote (2003 Saab 9-3 era key fob), 433.92 MHz.

Reverse engineered from one key with Lock, Unlock and Boot (trunk) buttons.
The key transmits about 70 kHz above 433.92 MHz.

OOK with Manchester coding at 976 us per half bit (512 baud),
the data is differential (a bit is 1 if the Manchester bit changes).
A transmission is about 220 ms:

- a 26 ms carrier preamble,
- one full frame of 55 Manchester bits (54 data bits),
- a 6 to 10 ms carrier separator,
- 1 to 3 short repeats of the first 14 Manchester bits, each after a separator.

Data layout of the 54 data bits:

    0CCCCCC0 100BBBB1 010BBBB0 RRRRRRRR RRRRRRRR RRRRRRRR RRRRRR

- C: 6 bit counter, counts down by one for each button press
- B: 4 bit button code, sent twice, one bit cleared per button:
  0x7 Lock, 0xb Unlock, 0xe Boot
- R: 30 bit rolling code, changes with every press and is not a linear
  checksum of the other bits, likely encrypted or a MAC

There is no fixed key ID in the clear. The decoder checks the fixed bits
and that both copies of the button code match.
*/

#define SAAB_MAN_BITS  55
#define SAAB_DATA_BITS (SAAB_MAN_BITS - 1)
#define SAAB_MIN_RUN   6 // half bits of carrier before a frame (preamble or separator)

/// Decode a frame starting at half bit pos, returns 1 and the 54 data bits in b on success.
static int saab_car_remote_frame(uint8_t const *row, unsigned len, unsigned pos, uint8_t *b)
{
    if (pos + 2 * SAAB_MAN_BITS > len) {
        return 0;
    }
    unsigned prev = 0;
    memset(b, 0, 7);
    for (unsigned i = 0; i < SAAB_MAN_BITS; ++i) {
        unsigned h0 = bitrow_get_bit(row, pos + 2 * i);
        unsigned h1 = bitrow_get_bit(row, pos + 2 * i + 1);
        if (h0 == h1) {
            return 0; // not Manchester
        }
        if (i > 0 && h0 != prev) {
            b[(i - 1) / 8] |= 0x80 >> ((i - 1) % 8);
        }
        prev = h0;
    }
    return 1;
}

static int saab_car_remote_decode(r_device *decoder, bitbuffer_t *bitbuffer)
{
    if (bitbuffer->num_rows != 1 || bitbuffer->bits_per_row[0] < SAAB_MIN_RUN + 1 + 2 * SAAB_MAN_BITS) {
        return DECODE_ABORT_LENGTH;
    }
    uint8_t const *row = bitbuffer->bb[0];
    unsigned len       = bitbuffer->bits_per_row[0];

    // the frame starts one half bit after a run of carrier
    uint8_t b[7];
    int found = 0;
    unsigned run = 0;
    for (unsigned i = 0; i < len && !found; ++i) {
        if (bitrow_get_bit(row, i)) {
            run++;
            continue;
        }
        if (run >= SAAB_MIN_RUN) {
            found = saab_car_remote_frame(row, len, i + 1, b);
        }
        run = 0;
    }
    if (!found) {
        return DECODE_ABORT_EARLY;
    }

    // check the fixed bits: 0CCCCCC0 100BBBB1 010BBBB0
    if ((b[0] & 0x81) != 0x00 || (b[1] & 0xe1) != 0x81 || (b[2] & 0xe1) != 0x40) {
        decoder_log_bitrow(decoder, 2, __func__, b, SAAB_DATA_BITS, "fixed bits mismatch");
        return DECODE_FAIL_SANITY;
    }
    int button = (b[1] >> 1) & 0xf;
    if (button != ((b[2] >> 1) & 0xf) || button == 0xf) {
        decoder_log_bitrow(decoder, 2, __func__, b, SAAB_DATA_BITS, "button mismatch");
        return DECODE_FAIL_SANITY;
    }

    int counter      = (b[0] >> 1) & 0x3f;
    uint32_t rolling = ((uint32_t)b[3] << 22) | ((uint32_t)b[4] << 14) | ((uint32_t)b[5] << 6) | (b[6] >> 2);

    char const *button_str = button == 0x7 ? "Lock"
            : button == 0xb                ? "Unlock"
            : button == 0xe                ? "Boot"
                                           : "Unknown";

    char code_str[16];
    snprintf(code_str, sizeof(code_str), "%08x", rolling);

    /* clang-format off */
    data_t *data = data_make(
            "model",        "",             DATA_STRING, "Saab-CarRemote",
            "button_code",  "Button Code",  DATA_INT,    button,
            "button_str",   "Button",       DATA_STRING, button_str,
            "counter",      "Counter",      DATA_INT,    counter,
            "code",         "Rolling Code", DATA_STRING, code_str,
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

static char const *const output_fields[] = {
        "model",
        "button_code",
        "button_str",
        "counter",
        "code",
        NULL,
};

r_device const saab_car_remote = {
        .name        = "Saab car remote (2003 9-3 key fob)",
        .modulation  = OOK_PULSE_PCM,
        .short_width = 976,
        .long_width  = 976,
        .reset_limit = 5000,
        .decode_fn   = &saab_car_remote_decode,
        .fields      = output_fields,
};
