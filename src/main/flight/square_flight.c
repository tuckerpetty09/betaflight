#include "flight/square_flight.h"

// Experimental simulation parameters.
// Angles are in degrees.
#define SQUARE_TILT_DEG 5.0f
#define MOVE_US 750000U
#define BRAKE_US 750000U
#define SETTLE_US 1000000U
#define INITIAL_SETTLE_US 2000000U
#define SIDE_US (MOVE_US + BRAKE_US + SETTLE_US)
#define TOTAL_US (INITIAL_SETTLE_US + 4U * SIDE_US)

bool squareFlightUpdate(
    squareFlightState_t *state,
    uint32_t nowUs,
    bool armed,
    bool requested,
    bool allowed,
    bool manualOverride
)
{
    state->rollTarget = 0.0f;
    state->pitchTarget = 0.0f;

    const bool risingEdge =
        requested && !state->previousRequest;

    state->previousRequest = requested;

    if (!armed) {
        state->active = false;
        state->completed = false;
        state->lockedOut = false;
        state->phase = 0;
        return false;
    }

    if (!requested || !allowed || manualOverride) {
        if (state->active) {
            state->lockedOut = true;
        }

        state->active = false;
        return false;
    }

    if (risingEdge &&
        !state->lockedOut &&
        !state->completed) {
        state->active = true;
        state->startTimeUs = nowUs;
    }

    if (!state->active) {
        return false;
    }

    const uint32_t elapsed =
        nowUs - state->startTimeUs;

    if (elapsed >= TOTAL_US) {
        state->active = false;
        state->completed = true;
        return false;
    }

    if (elapsed < INITIAL_SETTLE_US) {
        state->phase = 0;
        return true;
    }

    const uint32_t movementTime =
        elapsed - INITIAL_SETTLE_US;

    const uint32_t side =
        movementTime / SIDE_US;

    const uint32_t withinSide =
        movementTime % SIDE_US;

    state->phase = side + 1;

    float command = 0.0f;

    if (withinSide < MOVE_US) {
        command = SQUARE_TILT_DEG;
    } else if (withinSide < MOVE_US + BRAKE_US) {
        command = -SQUARE_TILT_DEG;
    }

    switch (side) {
        case 0:
            state->pitchTarget = command;
            break;

        case 1:
            state->rollTarget = command;
            break;

        case 2:
            state->pitchTarget = -command;
            break;

        case 3:
            state->rollTarget = -command;
            break;

        default:
            state->active = false;
            return false;
    }

    return true;
}
