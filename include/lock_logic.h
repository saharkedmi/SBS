#pragma once
#include <stdint.h>

// =====================================================================
// Decides when the bolts may move out. Plain C++ with no Arduino calls,
// so it runs in the unit tests on a PC (test/test_lock_logic).
//
// The bolts are slide bolts: extending them while the door is open stops
// the door from closing, so nothing here ever locks unless the door
// sensor has read "closed" for DOOR_SETTLE_MS.
// =====================================================================
#define DOOR_DEBOUNCE_MS 50
#define DOOR_SETTLE_MS   2000    // door must stay closed this long before locking
#define LOCK_HOLD_MS     10000   // time to pull the door open after an unlock
#define LOCK_RETRY_MS    60000   // wait after a failed lock before trying again
#define LOCK_MAX_FAILS   3       // then give up until the door moves or someone unlocks

enum BoltPos : uint8_t { BOLT_UNKNOWN = 0, BOLT_LOCKED = 1, BOLT_UNLOCKED = 2 };

struct LockLogic {
    bool     doorClosed        = false;  // debounced
    uint32_t closedSince       = 0;
    bool     rawClosed         = false;
    uint32_t rawSince          = 0;
    bool     holdActive        = false;  // unlocked, door not opened yet
    uint32_t unlockAt          = 0;
    uint8_t  fails             = 0;      // failed locks in a row
    uint32_t failedAt          = 0;

    void begin(bool closed, uint32_t now) {
        doorClosed = rawClosed = closed;
        closedSince = rawSince = now;
        holdActive = false;
    }

    // Returns true when the debounced door state changed.
    bool sample(bool closed, uint32_t now) {
        if (closed != rawClosed) { rawClosed = closed; rawSince = now; }
        if (rawClosed == doorClosed || now - rawSince < DOOR_DEBOUNCE_MS) return false;
        doorClosed = rawClosed;
        fails = 0;
        if (doorClosed) closedSince = now;
        else            holdActive  = false;   // opened: lock as soon as it closes again
        return true;
    }

    void onUnlock(uint32_t now) { holdActive = true; unlockAt = now; fails = 0; }
    void onLockFailed(uint32_t now) { if (fails < 255) fails++; failedAt = now; }
    void onLocked() { fails = 0; }
    bool gaveUp() const { return fails >= LOCK_MAX_FAILS; }

    bool shouldLock(BoltPos bolt, uint32_t now) const {
        if (bolt == BOLT_LOCKED)                            return false;
        if (!doorClosed || !rawClosed)                      return false;
        if (now - closedSince < DOOR_SETTLE_MS)             return false;
        // signed: unlockAt may be a moment ahead of now, it is set by another task
        if (holdActive && (int32_t)(now - unlockAt) < LOCK_HOLD_MS) return false;
        if (gaveUp())                                       return false;
        if (fails && (int32_t)(now - failedAt) < LOCK_RETRY_MS) return false;
        return true;
    }
};
