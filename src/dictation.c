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

/* Remote dictation, see dictation.h for the overview.
 *
 * Dictation board (the one connected to REMOTE_DICTATION_OUTPUT, with the keyboard):
 *   - core1: redirects the dictation key, opens the window (dictation_filter_report)
 *   - core0: takes text from its computer while the window is open (dictation_receive)
 *            and moves it to the other board (dictation_task)
 *
 * Typing board (the other one):
 *   - core1: collects text from the dictation board (handle_dictation_text_msg)
 *   - core0: types it, one key press and release at a time (dictation_task)
 *
 * Text crosses cores through pico queues, which are safe to use from both. */

#include "main.h"

#ifdef DH_REMOTE_DICTATION

/* Bytes of text waiting to be sent on (all of it, at most) or typed */
#define TEXT_QUEUE_LENGTH  (REMOTE_DICTATION_MAX_CHARS + 64)
#define KBD_QUEUE_BACKLOG  2    /* Typed reports allowed to wait for the computer */
#define EVENT_QUEUE_LENGTH 8
#define EVENT_MAX_AGE_MS   1000 /* Events nobody read by then are stale */
/* One packet of text every this often (about 700 characters a second, a bit faster than the other
   board types). Keeps the serial link free for keys and mouse. */
#define FORWARD_INTERVAL_US 10000

#define IS_DICTATION_BOARD (BOARD_ROLE == REMOTE_DICTATION_OUTPUT)

static queue_t text_queue;

typedef struct {
    uint8_t  event;
    uint8_t  window;
    uint32_t at_ms;
} dictation_event_t;

/* Events wait here rather than in the shared HID queue: if the computer never reads the
   dictation interface, they must not hold up the reports queued behind them. */
static queue_t event_queue;

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

/* ==================================================== *
 * Dictation board: the window
 * ==================================================== */

static struct {
    volatile bool     open;        /* Text is accepted */
    volatile bool     held;        /* Key is down, the window can't close yet */
    volatile uint32_t closes_at;   /* ms since boot, once the key is up */
    volatile uint32_t number;      /* Counts windows, so core0 notices a new one */
} window;

/* Text bytes taken in the current window (core0 only) */
static uint16_t accepted;
static uint32_t accepted_window;

/* Either core. When the queue is full, the oldest event makes way. */
static void send_event(uint8_t event) {
    dictation_event_t ev = {.event = event, .window = (uint8_t)window.number, .at_ms = now_ms()};
    dictation_event_t oldest;

    if (!queue_try_add(&event_queue, &ev) && queue_try_remove(&event_queue, &oldest))
        queue_try_add(&event_queue, &ev);
}

/* core0: hand the next event to the computer once it reads the interface */
static void event_task(device_t *state) {
    dictation_event_t ev;

    while (queue_try_peek(&event_queue, &ev)) {
        if (now_ms() - ev.at_ms > EVENT_MAX_AGE_MS) {
            queue_try_remove(&event_queue, &ev);
            continue;
        }

        /* In config mode, this interface number belongs to the config interface */
        if (state->config_mode_active || !tud_hid_n_ready(ITF_NUM_HID_DICTATION))
            return;

        uint8_t report[DICTATION_IN_REPORT_LEN] = {ev.event, ev.window};

        if (tud_hid_n_report(ITF_NUM_HID_DICTATION, REPORT_ID_NONE, report, sizeof(report)))
            queue_try_remove(&event_queue, &ev);
        return;
    }
}

static void window_close(uint8_t event) {
    window.open = false;
    send_event(event);
}

/* ==================================================== *
 * Dictation board: redirecting the key (core1)
 * ==================================================== */

static bool    redirecting;
static uint8_t redirect_idx; /* The keyboard holding the key */

/* Remove every occurrence of key from the report */
static void strip_key(hid_keyboard_report_t *report, uint8_t key) {
    for (int i = 0; i < KEYS_IN_USB_REPORT; i++) {
        if (report->keycode[i] == key)
            report->keycode[i] = HID_KEY_NONE;
    }
}

/* True if the report is the dictation key on its own */
static bool only_dictation_key(const hid_keyboard_report_t *report) {
    bool found = false;

    if (report->modifier)
        return false;

    for (int i = 0; i < KEYS_IN_USB_REPORT; i++) {
        uint8_t key = report->keycode[i];

        if (key == REMOTE_DICTATION_KEY)
            found = true;
        else if (key != HID_KEY_NONE)
            return false;
    }

    return found;
}

/* Press or release the dictation key on this board's own keyboard interface */
static void send_dictation_key(device_t *state, bool pressed) {
    hid_keyboard_report_t report = {0};

    if (pressed)
        report.keycode[0] = REMOTE_DICTATION_KEY;

    queue_kbd_report(&report, state);
}

/* The key came up (or its keyboard went away): release it, start the countdown */
static void end_redirect(device_t *state) {
    redirecting = false;

    window.closes_at = now_ms() + REMOTE_DICTATION_ARM_MS;
    window.held      = false;
    send_event(DICTATION_EVENT_KEY_UP);
    send_dictation_key(state, false);
}

void dictation_keyboard_gone(device_t *state) {
    if (IS_DICTATION_BOARD && redirecting)
        end_redirect(state);
}

void dictation_filter_report(device_t *state, hid_keyboard_report_t *report, uint8_t device_idx) {
    if (!IS_DICTATION_BOARD || device_idx >= MAX_DEVICES)
        return;

    if (!redirecting) {
        /* Our computer is active, so the key reaches it the usual way */
        if (CURRENT_BOARD_IS_ACTIVE_OUTPUT || !only_dictation_key(report))
            return;

        redirecting  = true;
        redirect_idx = device_idx;

        /* A new press opens a fresh window, whatever happened to the last one */
        window.held = true;
        window.number++;
        window.open = true;
        send_event(DICTATION_EVENT_KEY_DOWN);
        send_dictation_key(state, true);
    } else if (device_idx != redirect_idx) {
        /* Another keyboard: its keys go to the active computer as usual */
        return;
    } else if (!key_in_report(REMOTE_DICTATION_KEY, report)) {
        end_redirect(state);
        return;
    }

    /* Keep the key away from the active computer for as long as it is held */
    strip_key(report, REMOTE_DICTATION_KEY);
    strip_key(&state->local_kbd_states[device_idx], REMOTE_DICTATION_KEY);
}

/* ==================================================== *
 * Dictation board: text from the helper app (core0)
 * ==================================================== */

static bool is_valid_char(uint8_t c) {
    return (c >= 0x20 && c <= 0x7e) || c == '\n' || c == '\t' || c == DICTATION_CHAR_POUND ||
           c == DICTATION_CHAR_EURO;
}

void dictation_receive(device_t *state, uint8_t const *buffer, uint16_t len) {
    if (!IS_DICTATION_BOARD || len < DICTATION_OUT_HDR_LEN)
        return;

    /* Outside the window, the computer has no say. Text meant for an earlier press is late. */
    if (!window.open || buffer[1] != (uint8_t)window.number)
        return;

    /* A new window starts counting from zero */
    if (accepted_window != window.number) {
        accepted_window = window.number;
        accepted        = 0;
    }

    uint8_t flags     = buffer[0];
    uint8_t text_len  = buffer[2];
    uint8_t const *tx = buffer + DICTATION_OUT_HDR_LEN;

    if (text_len > DICTATION_OUT_TEXT_MAX || text_len > len - DICTATION_OUT_HDR_LEN)
        return;

    for (int i = 0; i < text_len; i++) {
        if (accepted >= REMOTE_DICTATION_MAX_CHARS)
            break;

        if (!is_valid_char(tx[i]))
            continue;

        if (!queue_try_add(&text_queue, &tx[i]))
            break;

        accepted++;
    }

    /* One text per press */
    if (flags & DICTATION_FLAG_END)
        window_close(DICTATION_EVENT_DONE);
}

/* Move waiting text to the other board, leaving room in the queue for keys and mouse */
static void forward_text(void) {
    static uint64_t next_at;
    uint64_t now = time_us_64();
    uint8_t data[1 + DICTATION_UART_CHARS] = {0};
    uint8_t count = 0;

    if (now < next_at || queue_get_level(&global_state.uart_tx_queue) >= UART_QUEUE_LENGTH / 4)
        return;

    while (count < DICTATION_UART_CHARS && queue_try_remove(&text_queue, &data[1 + count]))
        count++;

    if (count == 0)
        return;

    data[0]  = count;
    next_at  = now + FORWARD_INTERVAL_US;
    queue_packet(data, DICTATION_TEXT_MSG, sizeof(data));
}

static void window_task(void) {
    uint32_t number = window.number;

    if (!window.open || window.held)
        return;

    /* Unless a new press opened another window meanwhile */
    if ((int32_t)(now_ms() - window.closes_at) >= 0 && number == window.number)
        window_close(DICTATION_EVENT_EXPIRED);
}

/* ==================================================== *
 * Typing board: text from the other board (core1)
 * ==================================================== */

void handle_dictation_text_msg(uart_packet_t *packet, device_t *state) {
    uint8_t count = packet->data[0];

    if (IS_DICTATION_BOARD || count > DICTATION_UART_CHARS)
        return;

    /* Only the active computer gets typed on */
    if (!CURRENT_BOARD_IS_ACTIVE_OUTPUT)
        return;

    for (int i = 0; i < count; i++) {
        if (is_valid_char(packet->data[1 + i]))
            queue_try_add(&text_queue, &packet->data[1 + i]);
    }
}

/* ==================================================== *
 * Typing board: the keys (core0)
 * ==================================================== */

#define SHIFT KEYBOARD_MODIFIER_LEFTSHIFT
#define ALT   KEYBOARD_MODIFIER_LEFTALT

/* Which key (and modifier) types a character with the macOS "British" layout on an
   Apple ISO keyboard. Returns false for characters it can't type. */
static bool map_char_british_mac(uint8_t c, uint8_t *modifier, uint8_t *key) {
    static const struct {
        uint8_t c;
        uint8_t modifier;
        uint8_t key;
    } punctuation[] = {
        {' ', 0, HID_KEY_SPACE},
        {'\n', SHIFT, HID_KEY_ENTER}, /* Shift+Return: a new line, not "send" in chat apps */
        {'\t', 0, HID_KEY_TAB},
        {'!', SHIFT, HID_KEY_1},
        {'@', SHIFT, HID_KEY_2},
        {DICTATION_CHAR_POUND, SHIFT, HID_KEY_3},
        {'#', ALT, HID_KEY_3},
        {DICTATION_CHAR_EURO, ALT, HID_KEY_2},
        {'$', SHIFT, HID_KEY_4},
        {'%', SHIFT, HID_KEY_5},
        {'^', SHIFT, HID_KEY_6},
        {'&', SHIFT, HID_KEY_7},
        {'*', SHIFT, HID_KEY_8},
        {'(', SHIFT, HID_KEY_9},
        {')', SHIFT, HID_KEY_0},
        {'-', 0, HID_KEY_MINUS},
        {'_', SHIFT, HID_KEY_MINUS},
        {'=', 0, HID_KEY_EQUAL},
        {'+', SHIFT, HID_KEY_EQUAL},
        {'[', 0, HID_KEY_BRACKET_LEFT},
        {'{', SHIFT, HID_KEY_BRACKET_LEFT},
        {']', 0, HID_KEY_BRACKET_RIGHT},
        {'}', SHIFT, HID_KEY_BRACKET_RIGHT},
        {';', 0, HID_KEY_SEMICOLON},
        {':', SHIFT, HID_KEY_SEMICOLON},
        {'\'', 0, HID_KEY_APOSTROPHE},
        {'"', SHIFT, HID_KEY_APOSTROPHE},
        {'\\', 0, HID_KEY_BACKSLASH},
        {'|', SHIFT, HID_KEY_BACKSLASH},
        {',', 0, HID_KEY_COMMA},
        {'<', SHIFT, HID_KEY_COMMA},
        {'.', 0, HID_KEY_PERIOD},
        {'>', SHIFT, HID_KEY_PERIOD},
        {'/', 0, HID_KEY_SLASH},
        {'?', SHIFT, HID_KEY_SLASH},
        {'`', 0, HID_KEY_GRAVE}, /* Key left of Z on an Apple ISO keyboard */
        {'~', SHIFT, HID_KEY_GRAVE},
    };

    *modifier = 0;

    if (c >= 'a' && c <= 'z') {
        *key = HID_KEY_A + (c - 'a');
        return true;
    }

    if (c >= 'A' && c <= 'Z') {
        *modifier = SHIFT;
        *key      = HID_KEY_A + (c - 'A');
        return true;
    }

    if (c >= '1' && c <= '9') {
        *key = HID_KEY_1 + (c - '1');
        return true;
    }

    if (c == '0') {
        *key = HID_KEY_0;
        return true;
    }

    for (int i = 0; i < ARRAY_SIZE(punctuation); i++) {
        if (punctuation[i].c == c) {
            *modifier = punctuation[i].modifier;
            *key      = punctuation[i].key;
            return true;
        }
    }

    return false;
}

static void type_task(device_t *state) {
    static bool key_down;
    hid_keyboard_report_t report = {0};
    uint8_t c;

    /* The output moved away: forget the rest, and don't leave a key held down */
    if (!CURRENT_BOARD_IS_ACTIVE_OUTPUT) {
        while (queue_try_remove(&text_queue, &c))
            ;

        /* The output switch's own release may have gone out before our last press */
        if (key_down)
            queue_kbd_report(&report, state);

        key_down = false;
        return;
    }

    if (!state->tud_connected || queue_get_level(&state->kbd_queue) >= KBD_QUEUE_BACKLOG)
        return;

    /* Every character is a press followed by a release, so repeated letters work */
    if (key_down) {
        queue_kbd_report(&report, state);
        key_down = false;
        return;
    }

    while (queue_try_remove(&text_queue, &c)) {
        if (!map_char_british_mac(c, &report.modifier, &report.keycode[0]))
            continue;

        queue_kbd_report(&report, state);
        key_down = true;
        return;
    }
}

/* ==================================================== *
 * Shared
 * ==================================================== */

void dictation_init(void) {
    queue_init(&text_queue, sizeof(uint8_t), TEXT_QUEUE_LENGTH);
    queue_init(&event_queue, sizeof(dictation_event_t), EVENT_QUEUE_LENGTH);
}

void dictation_task(device_t *state) {
    if (IS_DICTATION_BOARD) {
        forward_text();
        window_task();
        event_task(state);
    } else {
        type_task(state);
    }
}

#endif
