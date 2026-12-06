// Debounced START button with short-press and long-press detection.
#pragma once
#include "config.h"

class Button {
public:
    enum class Event { None, ShortPress, LongPress };

    explicit Button(uint8_t pin) : pin_(pin) {}

    void begin() { pinMode(pin_, INPUT_PULLUP); }

    // Call often. ShortPress fires on release; LongPress fires once while still held.
    Event update() {
        uint32_t now = millis();
        bool raw = digitalRead(pin_) == LOW;

        if (raw != lastRaw_) {
            lastRaw_ = raw;
            lastChange_ = now;
        }
        if (now - lastChange_ < ui_cfg::DEBOUNCE_MS || raw == pressed_) {
            // Not stable yet, or no change: only check for a long hold.
            if (pressed_ && !longFired_ && now - pressedAt_ >= ui_cfg::LONG_PRESS_MS) {
                longFired_ = true;
                return Event::LongPress;
            }
            return Event::None;
        }

        pressed_ = raw;
        if (pressed_) {
            pressedAt_ = now;
            longFired_ = false;
            return Event::None;
        }

        // Released.
        if (longFired_ || now - lastShortAt_ < ui_cfg::PRESS_LOCKOUT_MS) return Event::None;
        lastShortAt_ = now;
        return Event::ShortPress;
    }

private:
    uint8_t pin_;
    bool lastRaw_ = false;
    bool pressed_ = false;
    bool longFired_ = false;
    uint32_t lastChange_ = 0;
    uint32_t pressedAt_ = 0;
    uint32_t lastShortAt_ = 0;
};
