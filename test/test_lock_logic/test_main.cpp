#include <unity.h>
#include "lock_logic.h"

void setUp() {}
void tearDown() {}

// Runs the logic every 10 ms like loop() does; returns the first time it
// asks to lock, or 0 if it never does.
static uint32_t runUntilLock(LockLogic& l, BoltPos b, bool closed, uint32_t from, uint32_t to) {
    for (uint32_t t = from; t != to; t += 10) {
        l.sample(closed, t);
        if (l.shouldLock(b, t)) return t;
    }
    return 0;
}

void test_never_locks_with_door_open() {
    LockLogic l; l.begin(false, 0);
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNKNOWN,  false, 10, 600000));
    l.onUnlock(600000);
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNLOCKED, false, 600000, 1200000));
}

void test_boot_with_door_closed_locks_after_settle() {
    LockLogic l; l.begin(true, 300);
    TEST_ASSERT_EQUAL_UINT32(300 + DOOR_SETTLE_MS, runUntilLock(l, BOLT_UNKNOWN, true, 300, 60000));
}

void test_already_locked_does_not_move() {
    LockLogic l; l.begin(true, 0);
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_LOCKED, true, 10, 60000));
}

void test_unlock_without_opening_relocks_after_hold() {
    LockLogic l; l.begin(true, 0);
    l.sample(true, 50000); l.onUnlock(50000);
    TEST_ASSERT_EQUAL_UINT32(50000 + LOCK_HOLD_MS, runUntilLock(l, BOLT_UNLOCKED, true, 50000, 100000));
}

void test_open_then_close_locks_after_settle() {
    LockLogic l; l.begin(true, 0);
    l.onUnlock(10000);
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNLOCKED, false, 12000, 300000));
    uint32_t t = runUntilLock(l, BOLT_UNLOCKED, true, 300000, 400000);
    TEST_ASSERT_EQUAL_UINT32(300000 + DOOR_DEBOUNCE_MS + DOOR_SETTLE_MS, t);
}

void test_bouncing_door_restarts_settle() {
    LockLogic l; l.begin(false, 0);
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNLOCKED, true,  1000, 2500));
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNLOCKED, false, 2500, 2700));
    TEST_ASSERT_EQUAL_UINT32(2700 + DOOR_DEBOUNCE_MS + DOOR_SETTLE_MS,
                             runUntilLock(l, BOLT_UNLOCKED, true, 2700, 9000));
}

void test_millis_wraparound() {
    LockLogic l; uint32_t t0 = 0xFFFFFC18u;   // 1000 ms before wrap
    l.begin(true, t0); l.onUnlock(t0);
    TEST_ASSERT_FALSE(l.shouldLock(BOLT_UNLOCKED, t0 + LOCK_HOLD_MS - 10));
    TEST_ASSERT_TRUE (l.shouldLock(BOLT_UNLOCKED, t0 + LOCK_HOLD_MS));
}

void test_failed_lock_waits_then_gives_up() {
    LockLogic l; l.begin(true, 0);
    uint32_t t = DOOR_SETTLE_MS;
    TEST_ASSERT_TRUE(l.shouldLock(BOLT_UNKNOWN, t));
    for (int i = 0; i < LOCK_MAX_FAILS - 1; i++) {
        l.onLockFailed(t);
        TEST_ASSERT_FALSE(l.shouldLock(BOLT_UNKNOWN, t + LOCK_RETRY_MS - 10));
        t += LOCK_RETRY_MS;
        TEST_ASSERT_TRUE(l.shouldLock(BOLT_UNKNOWN, t));
    }
    l.onLockFailed(t);
    TEST_ASSERT_TRUE(l.gaveUp());
    TEST_ASSERT_EQUAL_UINT32(0, runUntilLock(l, BOLT_UNKNOWN, true, t, t + 600000));
    // Opening and closing the door starts over
    t += 600000;
    runUntilLock(l, BOLT_UNKNOWN, false, t, t + 1000);
    TEST_ASSERT_NOT_EQUAL(0, runUntilLock(l, BOLT_UNKNOWN, true, t + 1000, t + 5000));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_never_locks_with_door_open);
    RUN_TEST(test_boot_with_door_closed_locks_after_settle);
    RUN_TEST(test_already_locked_does_not_move);
    RUN_TEST(test_unlock_without_opening_relocks_after_hold);
    RUN_TEST(test_open_then_close_locks_after_settle);
    RUN_TEST(test_bouncing_door_restarts_settle);
    RUN_TEST(test_millis_wraparound);
    RUN_TEST(test_failed_lock_waits_then_gives_up);
    return UNITY_END();
}
