// Load cell access and the non-blocking "settle, then average several readings" weighing.
//
// Each pellet is weighed relative to a fresh zero taken with the pan empty:
//   zero() -> drop pellet -> start() -> update() until it returns true.
#pragma once
#include "config.h"

namespace weigher {

void begin();

// Zero the scale with the pan empty. Logs how far the reading had moved since
// the last zero (normally a small amount after each knock).
void zero();

// Start weighing a pellet that was just dropped on the zeroed pan.
void start();

// Call repeatedly while weighing (each call takes at most one reading, so the
// button stays responsive). Returns true once finished, with the pellet
// weight in grains written to `grains`.
bool update(float& grains);

}  // namespace weigher
