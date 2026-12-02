#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool active;
    bool completed;
    bool lockedOut;
    bool previousRequest;
    uint32_t startTimeUs;
    uint8_t phase;
    float rollTarget;
    float pitchTarget;
} squareFlightState_t;

bool squareFlightUpdate(
    squareFlightState_t *state,
    uint32_t nowUs,
    bool armed,
    bool requested,
    bool allowed,
    bool manualOverride
);
