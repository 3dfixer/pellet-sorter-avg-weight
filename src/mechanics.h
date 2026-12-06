// The moving parts: pellet dispenser, bin sorter chute and knocker servo.
// All moves block until finished.
#pragma once
#include "config.h"

namespace mechanics {

void begin();

// Turn the dispenser to the next hole so one pellet drops onto the scale.
// Returns false if the index sensor was never seen (jam).
bool dispenseNext();

// Find the sorter's home sensor and set the position. Returns false on timeout.
bool homeSorter();

// Rotate the sorter chute to a bin.
void moveSorterTo(Bin bin);

// Sweep the pan with the knocker servo and return it to rest.
void knock();

}  // namespace mechanics
