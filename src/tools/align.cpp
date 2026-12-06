// TEMPORARY TOOL: check sorter homing and bin alignment.
//
// Upload with:   pio run -e align -t upload   (then open the Serial Monitor, 115200)
// Go back to the normal firmware with the usual Upload (default environment).
//
// Type a command and press Enter:
//   h        home the sorter (with the current backoff)
//   0..5     move the chute to that bin
//   +N / -N  jog N steps (just + or - = 1 step)
//   b N      set the home backoff to N steps and re-home
//   c        cycle through all bins, 2 s each
//   k        fire the knocker (drop a test pellet through the chute)
//   s        status: sensor, position, offset from nearest bin, suggested backoff
//   ?        this help
// START button: short press = next bin.
//
// To align: go to a bin, jog until the chute is centred on it, then press s.
// It prints the HOME_BACKOFF_STEPS value that would centre that bin.
// If different bins suggest different values, the bin spacing (BIN_ANGLE_DEG)
// is off rather than the backoff.

#include <Arduino.h>
#include "button.h"
#include "config.h"
#include "display.h"
#include "mechanics.h"

namespace {

Button startButton(pins::START_BUTTON);
long backoff = sorter_cfg::HOME_BACKOFF_STEPS;
int currentBin = -1;  // -1 = not at a bin (after jogging) or not homed
bool homed = false;

char line[32];
uint8_t lineLen = 0;

void printHelp() {
    Serial.println();
    Serial.println("=== Sorter alignment tool ===");
    Serial.println("h        home");
    Serial.println("0..5     go to bin");
    Serial.println("+N / -N  jog N steps (default 1)");
    Serial.println("b N      set backoff to N and re-home");
    Serial.println("c        cycle through all bins");
    Serial.println("k        knock");
    Serial.println("s        status + suggested backoff");
    Serial.println("START    next bin");
    Serial.println();
}

// Nearest bin to the current position, and how far we are from it.
void nearestBin(int& bin, long& offset) {
    long pos = mechanics::sorterPosition();
    bin = lround(pos / sorter_cfg::STEPS_PER_BIN);
    bin = constrain(bin, 0, NUM_BINS - 1);
    offset = pos - mechanics::sorterBinPosition((Bin)bin);
}

void updateLcd() {
    int bin;
    long offset;
    nearestBin(bin, offset);
    char l0[21], l1[21], l2[21], l3[21];
    snprintf(l0, sizeof(l0), "ALIGN TOOL");
    snprintf(l1, sizeof(l1), "Bin %d %-6s off%+ld", bin, SorterStats::binName((Bin)bin), offset);
    snprintf(l2, sizeof(l2), "Pos %ld  Backoff %ld", mechanics::sorterPosition(), backoff);
    snprintf(l3, sizeof(l3), "Sensor: %s", mechanics::sorterHomeSensorTriggered() ? "TRIGGERED" : "clear");
    display::showLines(l0, l1, l2, l3);
}

void printStatus() {
    int bin;
    long offset;
    nearestBin(bin, offset);
    long pos = mechanics::sorterPosition();

    Serial.printf("Home sensor: %s\n", mechanics::sorterHomeSensorTriggered() ? "TRIGGERED" : "clear");
    Serial.printf("Position: %ld steps (%.1f deg)\n", pos, pos * 360.0f / sorter_cfg::STEPS_PER_REV);
    Serial.printf("Nearest bin: %d %s, offset %+ld steps (%+.1f deg)\n", bin,
                  SorterStats::binName((Bin)bin), offset, offset * 360.0f / sorter_cfg::STEPS_PER_REV);
    Serial.printf("Current backoff: %ld\n", backoff);
    if (homed) {
        long suggested = backoff - mechanics::sorterHomingDirection() * offset;
        Serial.printf("If the chute is centred on bin %d now, use HOME_BACKOFF_STEPS = %ld\n", bin, suggested);
    } else {
        Serial.println("(not homed - press h)");
    }
    Serial.println("Bin positions:");
    for (uint8_t b = 0; b < NUM_BINS; b++) {
        Serial.printf("  bin %u %-6s %4ld steps\n", b, SorterStats::binName((Bin)b),
                      mechanics::sorterBinPosition((Bin)b));
    }
    updateLcd();
}

void home() {
    Serial.printf("Homing with backoff %ld...\n", backoff);
    homed = mechanics::homeSorter(backoff);
    if (!homed) {
        Serial.println("HOMING FAILED: home sensor not found (check sensor/wiring)");
        display::showLines("ALIGN TOOL", "HOMING FAILED", "check home sensor");
        currentBin = -1;
        return;
    }
    Serial.printf("Homed, turning direction %+d. Chute is now at bin %u (Target).\n",
                  mechanics::sorterHomingDirection(), sorter_cfg::HOME_BIN);
    currentBin = sorter_cfg::HOME_BIN;
    updateLcd();
}

void goToBin(int bin) {
    if (!homed) {
        Serial.println("Not homed - press h first");
        return;
    }
    mechanics::moveSorterTo((Bin)bin);
    currentBin = bin;
    Serial.printf("At bin %d %s (position %ld)\n", bin, SorterStats::binName((Bin)bin),
                  mechanics::sorterPosition());
    updateLcd();
}

void jog(long steps) {
    mechanics::jogSorter(steps);
    currentBin = -1;
    int bin;
    long offset;
    nearestBin(bin, offset);
    Serial.printf("Jogged %+ld -> position %ld, bin %d offset %+ld\n", steps,
                  mechanics::sorterPosition(), bin, offset);
    updateLcd();
}

void handleCommand(char* cmd) {
    while (*cmd == ' ') cmd++;
    if (*cmd == '\0') return;

    char c = cmd[0];
    if (c >= '0' && c <= '0' + NUM_BINS - 1 && cmd[1] == '\0') {
        goToBin(c - '0');
    } else if (c == '+' || c == '-') {
        long n = cmd[1] ? atol(cmd + 1) : 1;
        jog(c == '+' ? n : -n);
    } else if (c == 'h') {
        home();
    } else if (c == 'b') {
        long n = atol(cmd + 1);
        if (n <= 0 || n > sorter_cfg::STEPS_PER_REV) {
            Serial.println("Usage: b N   (N = 1..400)");
            return;
        }
        backoff = n;
        home();
    } else if (c == 'c') {
        for (int b = 0; b < NUM_BINS; b++) {
            goToBin(b);
            delay(2000);
        }
    } else if (c == 'k') {
        Serial.println("Knock");
        mechanics::knock();
    } else if (c == 's') {
        printStatus();
    } else if (c == '?') {
        printHelp();
    } else {
        Serial.printf("Unknown command '%s' - type ? for help\n", cmd);
    }
}

void readSerial() {
    while (Serial.available()) {
        char ch = Serial.read();
        if (ch == '\r' || ch == '\n') {
            line[lineLen] = '\0';
            handleCommand(line);
            lineLen = 0;
        } else if (lineLen < sizeof(line) - 1) {
            line[lineLen++] = ch;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    display::begin();
    display::showLines("ALIGN TOOL", "Homing...");
    startButton.begin();
    mechanics::begin();
    delay(500);
    printHelp();
    home();
}

void loop() {
    readSerial();
    if (startButton.update() == Button::Event::ShortPress && homed) {
        int next = currentBin < 0 ? 0 : (currentBin + 1) % NUM_BINS;
        goToBin(next);
    }
}
