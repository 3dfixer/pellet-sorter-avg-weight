// Logs how long each part of the cycle takes. Switch on with TIMING_LOG in config.h.
#pragma once
#include "config.h"

// Logs "[TIME] label: N ms" when it goes out of scope.
//   { ScopeTimer t("knock"); mechanics::knock(); }
class ScopeTimer {
public:
    explicit ScopeTimer(const char* label) : label_(label), start_(millis()) {}
    ~ScopeTimer() {
        if (TIMING_LOG) Serial.printf("[TIME] %-28s %6lu ms\n", label_, millis() - start_);
    }

private:
    const char* label_;
    uint32_t start_;
};

inline void logTime(const char* label, uint32_t ms) {
    if (TIMING_LOG) Serial.printf("[TIME] %-28s %6lu ms\n", label, (unsigned long)ms);
}
