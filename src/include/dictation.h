/*
 * This file is part of DeskHop (https://github.com/hrvach/deskhop).
 * Copyright (c) 2025 Hrvoje Cavrak
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, version 3.
 *
 * See the file LICENSE for the full license text.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Remote dictation (DH_REMOTE_DICTATION build option).
 *
 * The dictation app runs on one computer only (REMOTE_DICTATION_OUTPUT, "the dictation
 * computer"). Holding the dictation key while the other computer is active:
 *
 *  1. sends the key to the dictation computer instead, for as long as it is held, so
 *     the dictation app records. The active computer never sees the key.
 *  2. opens a short window in which a helper app on the dictation computer may hand
 *     over the dictated text, through a small HID interface of its own.
 *  3. the text goes to the other board, which types it on the active computer.
 *
 * Text is only accepted from the moment the key goes down until REMOTE_DICTATION_ARM_MS
 * after it comes up, and only once per press, so nothing can type on the other
 * computer without someone pressing the key on the desk. */

/* ---------- Dictation HID interface (dictation computer <-> board) ---------- */

/* Normal mode only. In config mode, interface 3 is the config interface instead. */
#define ITF_NUM_HID_DICTATION 3

#define DICTATION_IN_REPORT_LEN  8  /* Board -> computer: event */
#define DICTATION_OUT_REPORT_LEN 32 /* Computer -> board: text chunk */

/* Out report: [0] flags, [1] window (from KEY_DOWN), [2] text length, [3..] text */
#define DICTATION_OUT_HDR_LEN  3
#define DICTATION_OUT_TEXT_MAX (DICTATION_OUT_REPORT_LEN - DICTATION_OUT_HDR_LEN)
#define DICTATION_FLAG_END     0x01 /* Last chunk of the text */

/* In report: [0] event, [1] window, counting presses (wraps). Text must name the window. */
enum dictation_event_e {
    DICTATION_EVENT_KEY_DOWN = 1, /* Dictation started, text may follow */
    DICTATION_EVENT_KEY_UP   = 2, /* Key released, text expected within the window */
    DICTATION_EVENT_DONE     = 3, /* Text received, window closed */
    DICTATION_EVENT_EXPIRED  = 4, /* Window closed without (all of) the text */
};

/* Text bytes: printable ASCII, '\n', '\t', and these two */
#define DICTATION_CHAR_POUND 0x80 /* £ */
#define DICTATION_CHAR_EURO  0x81 /* € */

/* ---------- Board to board ---------- */
#define DICTATION_UART_CHARS 7 /* Text bytes per DICTATION_TEXT_MSG: [0] count, [1..7] text */

#ifdef DH_REMOTE_DICTATION

/* Called for every keyboard report after hotkeys were checked. Takes the dictation key
   out of the report and the stored keyboard state while it is being redirected. */
void dictation_filter_report(device_t *state, hid_keyboard_report_t *report, uint8_t device_idx);

/* A report arrived on the dictation interface (core0) */
void dictation_receive(device_t *state, uint8_t const *buffer, uint16_t len);

/* Text from the other board, to be typed here (core1) */
void handle_dictation_text_msg(uart_packet_t *packet, device_t *state);

/* The keyboard was unplugged (core1): don't leave the key held or the window open */
void dictation_keyboard_gone(device_t *state);

/* Moves text to the other board, types received text, closes the window (core0) */
void dictation_task(device_t *state);

void dictation_init(void);

#else

static inline void dictation_filter_report(device_t *state, hid_keyboard_report_t *report, uint8_t device_idx) {
    (void)state; (void)report; (void)device_idx;
}
static inline void dictation_init(void) {}
static inline void dictation_keyboard_gone(device_t *state) { (void)state; }

#endif
