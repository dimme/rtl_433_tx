/** @file
    POCSAG pager protocol (512, 1200 and 2400 baud).

    Copyright (C) 2026 Dimme

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.
 */

#include "decoder.h"

#include <stdlib.h>

/**
POCSAG pager protocol (512, 1200 and 2400 baud).

POCSAG (ITU-R M.584) is a one-way paging protocol, used on VHF/UHF by paging
networks, fire/rescue alerting and industrial alarm systems. Tested with a
1200 baud alarm network on 161.437 MHz.

The modulation is 2-FSK (NRZ) with +-4.5 kHz deviation, 512, 1200 or 2400 baud.
The signal is narrow and the FSK shift small compared to the usual ISM devices:
use the min/max FSK detector and a strong FM post-demod low-pass filter, e.g.

    rtl_433 -f 161.437M -s 250k -Y minmax -Y filter=1500 -R <pocsag1200>

(see conf/pocsag.conf). The polarity of the data is auto-detected from the
sync codeword.

A transmission is a preamble of at least 576 bits of alternating 1010,
followed by one or more batches. Each batch is a sync codeword (0x7CD215D8)
followed by 8 frames of 2 codewords each. A codeword is 32 bits:

    Address codeword:  0AAAAAAA AAAAAAAA AAAFFCCC CCCCCCCP
    Message codeword:  1DDDDDDD DDDDDDDD DDDDCCCC CCCCCCCP
    Idle codeword:     0x7A89C197

- A: upper 18 bits of the 21 bit address (RIC), the low 3 bits are the frame number
- F: 2 bit function code (source), often 0 for numeric and 3 for alphanumeric
- D: 20 message bits
- C: BCH(31,21) check bits, generator 0x769
- P: even parity over the whole codeword

A message is an address codeword followed by message codewords, it ends at
the next address or idle codeword, and may span batches.
Numeric messages are 4 bit BCD digits ("0123456789*U -)("), alphanumeric
messages are 7 bit ASCII characters, both sent LSB first.

The decoder corrects up to 2 bit errors per codeword. The message type is
taken from the function code: 0 is numeric, anything else alphanumeric.
A message with only an address is reported as tone-only.

National variants of 7 bit ASCII (ISO 646) are common, e.g. Swedish
networks send "|" for "o with diaeresis". Select the character set with
a decoder argument, the text is output as UTF-8:

- charset=ascii: plain ASCII (default)
- charset=se: Swedish / Finnish, [\]{|} are ÄÖÅäöå
- charset=dk: Danish / Norwegian, [\]{|} are ÆØÅæøå
- charset=de: German, @[\]{|}~ are §ÄÖÜäöüß

e.g. `-R 401:charset=se`.
*/

#define POCSAG_SYNC        0x7cd215d8
#define POCSAG_IDLE        0x7a89c197
#define POCSAG_BCH_POLY    0x769
#define POCSAG_MAX_CHARS   512
#define POCSAG_SYNC_ERRORS 2
#define POCSAG_MAX_BAD_CWS 2

static int popcount32(uint32_t v)
{
    int n = 0;
    for (; v; v &= v - 1) {
        n++;
    }
    return n;
}

/// Remainder of the 31 bit BCH code word (bits 31..1) by the generator polynomial.
static unsigned pocsag_bch_syndrome(uint32_t cw)
{
    uint32_t r = cw >> 1;
    for (int i = 30; i >= 10; --i) {
        if (r & (1u << i)) {
            r ^= (uint32_t)POCSAG_BCH_POLY << (i - 10);
        }
    }
    return r & 0x3ff;
}

static int pocsag_valid(uint32_t cw)
{
    return pocsag_bch_syndrome(cw) == 0 && (popcount32(cw) & 1) == 0;
}

/// Correct up to 2 bit errors, returns the number of corrected bits or -1 if uncorrectable.
static int pocsag_correct(uint32_t *cw)
{
    if (pocsag_valid(*cw)) {
        return 0;
    }
    for (int i = 0; i < 32; ++i) {
        uint32_t c = *cw ^ (1u << i);
        if (pocsag_valid(c)) {
            *cw = c;
            return 1;
        }
    }
    for (int i = 0; i < 32; ++i) {
        for (int j = i + 1; j < 32; ++j) {
            uint32_t c = *cw ^ (1u << i) ^ (1u << j);
            if (pocsag_valid(c)) {
                *cw = c;
                return 2;
            }
        }
    }
    return -1;
}

static uint32_t pocsag_get_word(uint8_t const *row, unsigned pos)
{
    uint32_t w = 0;
    for (unsigned i = 0; i < 32; ++i) {
        w = (w << 1) | bitrow_get_bit(row, pos + i);
    }
    return w;
}

/// Search for a sync codeword (or its inverse) from bit position start, returns position or -1.
static int pocsag_find_sync(uint8_t const *row, unsigned len, unsigned start, uint32_t *invert)
{
    if (len < 32 || start > len - 32) {
        return -1;
    }
    uint32_t w = pocsag_get_word(row, start);
    for (unsigned pos = start;; ++pos) {
        if (popcount32(w ^ POCSAG_SYNC) <= POCSAG_SYNC_ERRORS) {
            *invert = 0;
            return (int)pos;
        }
        if (popcount32(~w ^ POCSAG_SYNC) <= POCSAG_SYNC_ERRORS) {
            *invert = 0xffffffff;
            return (int)pos;
        }
        if (pos + 32 >= len) {
            return -1;
        }
        w = (w << 1) | bitrow_get_bit(row, pos + 32);
    }
}

/**
Read the codeword at pos, re-aligning by up to 2 bits on a bit slip.

A slip shifts all following codewords. As the BCH code is cyclic a shifted
codeword is often within 2 bits of another valid codeword, so a codeword
that needs correction is also tried at nearby offsets. A shift is accepted
if it gives an error free codeword followed by another one (or a sync).
*/
static int pocsag_read_cw(r_device *decoder, uint8_t const *row, unsigned len, unsigned *pos, uint32_t invert, uint32_t *cw)
{
    static int const shifts[] = {-1, 1, -2, 2};

    uint32_t w = pocsag_get_word(row, *pos) ^ invert;
    int fix    = pocsag_correct(&w);
    for (unsigned k = 0; fix != 0 && k < sizeof(shifts) / sizeof(*shifts); ++k) {
        int p = (int)*pos + shifts[k];
        if (p < 0 || (unsigned)p + 64 > len) {
            continue;
        }
        uint32_t c = pocsag_get_word(row, (unsigned)p) ^ invert;
        uint32_t n = pocsag_get_word(row, (unsigned)p + 32) ^ invert;
        if (pocsag_valid(c) && (pocsag_valid(n) || popcount32(n ^ POCSAG_SYNC) <= POCSAG_SYNC_ERRORS)) {
            decoder_logf(decoder, 1, __func__, "bit slip of %d at %u", shifts[k], *pos);
            *pos = (unsigned)p;
            *cw  = c;
            return 0;
        }
    }
    *cw = w;
    return fix;
}

typedef struct {
    int active;
    uint32_t address;
    int function;
    int codewords;
    int errors;
    int corrected;
    // alphanumeric (7 bit) and numeric (4 bit) decoding, both LSB first
    char alpha[POCSAG_MAX_CHARS + 1];
    char numeric[POCSAG_MAX_CHARS + 1];
    unsigned alpha_len, alpha_bits, alpha_acc;
    unsigned numeric_len, numeric_bits, numeric_acc;
} pocsag_msg_t;

static void pocsag_msg_start(pocsag_msg_t *msg, uint32_t address, int function, int corrected)
{
    memset(msg, 0, sizeof(*msg));
    msg->active    = 1;
    msg->address   = address;
    msg->function  = function;
    msg->corrected = corrected;
}

static void pocsag_msg_add(pocsag_msg_t *msg, uint32_t cw)
{
    static char const bcd[] = "0123456789*U -)(";

    msg->codewords++;
    for (int i = 30; i >= 11; --i) {
        unsigned bit = (cw >> i) & 1;

        msg->alpha_acc |= bit << msg->alpha_bits++;
        if (msg->alpha_bits == 7) {
            if (msg->alpha_len < POCSAG_MAX_CHARS) {
                msg->alpha[msg->alpha_len++] = (char)msg->alpha_acc;
            }
            msg->alpha_acc  = 0;
            msg->alpha_bits = 0;
        }

        msg->numeric_acc |= bit << msg->numeric_bits++;
        if (msg->numeric_bits == 4) {
            if (msg->numeric_len < POCSAG_MAX_CHARS) {
                msg->numeric[msg->numeric_len++] = bcd[msg->numeric_acc];
            }
            msg->numeric_acc  = 0;
            msg->numeric_bits = 0;
        }
    }
}

/// National ISO 646 replacements (UTF-8) for the ASCII codes @ [ \ ] { | } ~, NULL keeps ASCII.
typedef struct {
    char const *name;
    char const *map[8];
} pocsag_charset_t;

static char const pocsag_charset_chars[] = "@[\\]{|}~";

static pocsag_charset_t const pocsag_charsets[] = {
        {"ascii", {NULL}},
        {"se", {NULL, "\xc3\x84", "\xc3\x96", "\xc3\x85", "\xc3\xa4", "\xc3\xb6", "\xc3\xa5", NULL}},
        {"dk", {NULL, "\xc3\x86", "\xc3\x98", "\xc3\x85", "\xc3\xa6", "\xc3\xb8", "\xc3\xa5", NULL}},
        {"de", {"\xc2\xa7", "\xc3\x84", "\xc3\x96", "\xc3\x9c", "\xc3\xa4", "\xc3\xb6", "\xc3\xbc", "\xc3\x9f"}},
};

/// Copy alphanumeric text as UTF-8, dropping trailing padding and escaping control characters.
static void pocsag_format_alpha(char *out, size_t out_size, char const *in, unsigned len, pocsag_charset_t const *charset)
{
    // trailing NUL, ETX and EOT are padding / terminators
    while (len > 0 && (in[len - 1] == 0x00 || in[len - 1] == 0x03 || in[len - 1] == 0x04)) {
        len--;
    }
    size_t o = 0;
    for (unsigned i = 0; i < len && o + 6 < out_size; ++i) {
        unsigned char c   = (unsigned char)in[i];
        char const *nat   = c ? strchr(pocsag_charset_chars, c) : NULL;
        char const *subst = nat ? charset->map[nat - pocsag_charset_chars] : NULL;
        if (subst) {
            size_t n = strlen(subst);
            memcpy(&out[o], subst, n);
            o += n;
        }
        else if (c >= 0x20 && c < 0x7f) {
            out[o++] = (char)c;
        }
        else if (c == '\n' || c == '\r') {
            out[o++] = ' ';
        }
        else {
            o += snprintf(&out[o], out_size - o, "<%02X>", c);
        }
    }
    out[o] = '\0';
}

static void pocsag_format_numeric(char *out, size_t out_size, char const *in, unsigned len)
{
    // trailing spaces are padding
    while (len > 0 && in[len - 1] == ' ') {
        len--;
    }
    if (len >= out_size) {
        len = out_size - 1;
    }
    memcpy(out, in, len);
    out[len] = '\0';
}

static int pocsag_msg_end(r_device *decoder, pocsag_msg_t *msg, int baud)
{
    if (!msg->active) {
        return 0;
    }
    msg->active = 0;

    char text[POCSAG_MAX_CHARS * 4 + 1];
    char const *type;
    if (msg->codewords == 0) {
        type    = "tone";
        text[0] = '\0';
    }
    else if (msg->function == 0) {
        type = "numeric";
        pocsag_format_numeric(text, sizeof(text), msg->numeric, msg->numeric_len);
    }
    else {
        type = "alpha";
        pocsag_charset_t const *charset = decoder_user_data(decoder);
        pocsag_format_alpha(text, sizeof(text), msg->alpha, msg->alpha_len, charset ? charset : &pocsag_charsets[0]);
    }

    /* clang-format off */
    data_t *data = data_make(
            "model",        "",                 DATA_STRING, "POCSAG",
            "id",           "Address",          DATA_INT,    msg->address,
            "function",     "Function",         DATA_INT,    msg->function,
            "baud",         "Baud",             DATA_INT,    baud,
            "type",         "Type",             DATA_STRING, type,
            "message",      "Message",          DATA_COND,   msg->codewords > 0, DATA_STRING, text,
            "corrected",    "Corrected bits",   DATA_COND,   msg->corrected > 0, DATA_INT, msg->corrected,
            "errors",       "Bad codewords",    DATA_COND,   msg->errors > 0,    DATA_INT, msg->errors,
            "mic",          "Integrity",        DATA_STRING, "BCH",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

static int pocsag_decode(r_device *decoder, bitbuffer_t *bitbuffer, int baud)
{
    pocsag_msg_t msg = {0};
    int events       = 0;
    int batches      = 0;

    for (unsigned r = 0; r < bitbuffer->num_rows; ++r) {
        uint8_t const *row = bitbuffer->bb[r];
        unsigned len       = bitbuffer->bits_per_row[r];
        uint32_t invert    = 0;

        int sync = pocsag_find_sync(row, len, 0, &invert);
        while (sync >= 0) {
            batches++;
            unsigned pos = (unsigned)sync + 32;

            // decode the batch first, a bit slip turns all following codewords into noise
            uint32_t cws[16];
            int fixes[16];
            int num_cws = 0;
            int bad     = 0;
            for (; num_cws < 16 && pos + 32 <= len; ++num_cws, pos += 32) {
                fixes[num_cws] = pocsag_read_cw(decoder, row, len, &pos, invert, &cws[num_cws]);
                bad += fixes[num_cws] < 0;
            }
            // noise is within 2 bits of a valid codeword about 1 in 4 times, drop unreliable batches
            if (bad > POCSAG_MAX_BAD_CWS) {
                decoder_logf(decoder, 1, __func__, "dropping batch with %d bad codewords", bad);
                msg.errors += num_cws;
                events += pocsag_msg_end(decoder, &msg, baud);
                num_cws = 0;
            }

            for (int i = 0; i < num_cws; ++i) {
                uint32_t cw   = cws[i];
                int corrected = fixes[i];

                if (corrected < 0) {
                    // keep the payload of a damaged message codeword, otherwise skip it
                    if (msg.active && (cw & 0x80000000)) {
                        msg.errors++;
                        pocsag_msg_add(&msg, cw);
                    }
                    else if (msg.active) {
                        msg.errors++;
                    }
                    continue;
                }
                if (cw == POCSAG_IDLE) {
                    events += pocsag_msg_end(decoder, &msg, baud);
                }
                else if (!(cw & 0x80000000)) {
                    events += pocsag_msg_end(decoder, &msg, baud);
                    uint32_t address = ((cw >> 13) & 0x3ffff) << 3 | (unsigned)(i / 2);
                    pocsag_msg_start(&msg, address, (cw >> 11) & 3, corrected);
                }
                else if (msg.active) {
                    msg.corrected += corrected;
                    pocsag_msg_add(&msg, cw);
                }
            }

            // the next batch should follow directly (allowing for a slip), otherwise search again
            static int const offsets[] = {0, -1, 1, -2, 2};
            sync = -1;
            for (unsigned k = 0; sync < 0 && k < sizeof(offsets) / sizeof(*offsets); ++k) {
                int p = (int)pos + offsets[k];
                if (p >= 0 && (unsigned)p + 32 <= len
                        && popcount32((pocsag_get_word(row, (unsigned)p) ^ invert) ^ POCSAG_SYNC) <= POCSAG_SYNC_ERRORS) {
                    sync = p;
                }
            }
            if (sync < 0) {
                events += pocsag_msg_end(decoder, &msg, baud);
                sync = pocsag_find_sync(row, len, pos, &invert);
            }
        }
        events += pocsag_msg_end(decoder, &msg, baud);
    }

    if (!batches) {
        return DECODE_ABORT_EARLY;
    }
    return events;
}

static int pocsag512_decode(r_device *decoder, bitbuffer_t *bitbuffer)
{
    return pocsag_decode(decoder, bitbuffer, 512);
}

static int pocsag1200_decode(r_device *decoder, bitbuffer_t *bitbuffer)
{
    return pocsag_decode(decoder, bitbuffer, 1200);
}

static int pocsag2400_decode(r_device *decoder, bitbuffer_t *bitbuffer)
{
    return pocsag_decode(decoder, bitbuffer, 2400);
}

static r_device *pocsag_create(r_device const *dev_template, char const *args)
{
    pocsag_charset_t const *charset = &pocsag_charsets[0];
    if (args && *args) {
        char const *val = args;
        if (!strncmp(val, "charset=", 8)) {
            val += 8;
        }
        charset = NULL;
        for (size_t i = 0; i < sizeof(pocsag_charsets) / sizeof(*pocsag_charsets); ++i) {
            if (!strcmp(val, pocsag_charsets[i].name)) {
                charset = &pocsag_charsets[i];
            }
        }
        if (!charset) {
            fprintf(stderr, "%s: unknown argument \"%s\", use charset=ascii|se|dk|de\n", dev_template->name, args);
            exit(1);
        }
    }
    r_device *dev = decoder_create(dev_template, sizeof(pocsag_charset_t));
    if (dev) {
        *(pocsag_charset_t *)decoder_user_data(dev) = *charset;
    }
    return dev;
}

extern r_device const pocsag512;
extern r_device const pocsag1200;
extern r_device const pocsag2400;

static r_device *pocsag512_create(char const *args)
{
    return pocsag_create(&pocsag512, args);
}

static r_device *pocsag1200_create(char const *args)
{
    return pocsag_create(&pocsag1200, args);
}

static r_device *pocsag2400_create(char const *args)
{
    return pocsag_create(&pocsag2400, args);
}

static char const *const output_fields[] = {
        "model",
        "id",
        "function",
        "baud",
        "type",
        "message",
        "corrected",
        "errors",
        "mic",
        NULL,
};

// Bit periods 1953.125, 833.333 and 416.667 us; the reset limit allows long runs of equal bits.
r_device const pocsag512 = {
        .name        = "POCSAG 512 baud pager",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 1e6f / 512,
        .long_width  = 1e6f / 512,
        .reset_limit = 64 * 1e6f / 512,
        .decode_fn   = &pocsag512_decode,
        .create_fn   = &pocsag512_create,
        .fields      = output_fields,
};

r_device const pocsag1200 = {
        .name        = "POCSAG 1200 baud pager",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 1e6f / 1200,
        .long_width  = 1e6f / 1200,
        .reset_limit = 64 * 1e6f / 1200,
        .decode_fn   = &pocsag1200_decode,
        .create_fn   = &pocsag1200_create,
        .fields      = output_fields,
};

r_device const pocsag2400 = {
        .name        = "POCSAG 2400 baud pager",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 1e6f / 2400,
        .long_width  = 1e6f / 2400,
        .reset_limit = 64 * 1e6f / 2400,
        .decode_fn   = &pocsag2400_decode,
        .create_fn   = &pocsag2400_create,
        .fields      = output_fields,
};
