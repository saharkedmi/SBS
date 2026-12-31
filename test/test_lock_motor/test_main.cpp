#include <unity.h>
#include <math.h>
#include "lock_motor.h"

void setUp() {}
void tearDown() {}

// Crank and bolt model: 0 deg = locked, 180 deg = open. An end sensor is
// active within the last 2 mm of the 18 mm travel.
struct Sim {
    LockMotor m;
    double   deg = 180, speed = 75;         // deg/s: half a turn in 2.4 s
    double   blockAt = -1; int blockDir = 0; // jam at this angle when turning this way (0 = both)
    bool     lockDead = false, openDead = false, lockStuck = false;
    uint32_t now = 1000;
    int      maxAttempt = 0;

    double bolt() const { return 9.0 * (1 - cos(deg * M_PI / 180)); }   // mm from locked
    bool lockEnd() const { return lockStuck || (!lockDead && bolt() < 2); }
    bool openEnd() const { return !openDead && bolt() > 16; }

    void step() {
        now += 5;
        bool jam = false;
        if (m.drive) {
            double next = deg + m.drive * speed * 0.005;
            if (blockAt >= 0 && (blockDir == 0 || blockDir == m.drive)) {
                double a = fmod(deg + 720, 360), b = a + m.drive * speed * 0.005;
                jam = (a < blockAt && b >= blockAt) || (a > blockAt && b <= blockAt);
            }
            if (!jam) deg = fmod(next + 720, 360);
        }
        m.tick(lockEnd(), openEnd(), jam, now);
        if (m.attempt > maxAttempt) maxAttempt = m.attempt;
    }
    uint32_t go(BoltPos to) {
        uint32_t t0 = now; m.start(to, now);
        while (m.busy() && now - t0 < 60000) step();
        return now - t0;
    }
    double offCentre(double c) const { double d = fabs(fmod(deg - c + 540, 360) - 180); return d; }
};

void test_lock_and_open_stop_near_dead_centre() {
    Sim s;
    uint32_t t = s.go(BOLT_LOCKED);
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_EQUAL(1, s.maxAttempt);
    TEST_ASSERT_TRUE(s.offCentre(0) < 15); TEST_ASSERT_TRUE(t < 3500);
    s.go(BOLT_UNLOCKED);
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_TRUE(s.offCentre(180) < 15);
}

void test_already_there_does_not_run() {
    Sim s; s.deg = 0;
    s.go(BOLT_LOCKED);
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_EQUAL(0, s.maxAttempt);
}

void test_jam_one_way_succeeds_the_other_way() {
    Sim s; s.blockAt = 270; s.blockDir = 1;     // locking first turns up from 180
    s.go(BOLT_LOCKED);
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_EQUAL(2, s.maxAttempt);
    TEST_ASSERT_TRUE(s.offCentre(0) < 15);
}

void test_solid_jam_gives_up_after_three_attempts() {
    Sim s; s.speed = 0;                          // shaft cannot move at all
    uint32_t t0 = s.now; s.m.start(BOLT_LOCKED, s.now);
    while (s.m.busy() && s.now - t0 < 60000) {
        s.now += 5; s.m.tick(false, false, s.m.drive != 0, s.now);
    }
    TEST_ASSERT_FALSE(s.m.reached); TEST_ASSERT_EQUAL(MF_JAM, s.m.fault);
    TEST_ASSERT_EQUAL(MOTOR_ATTEMPTS, s.m.attempt);
    TEST_ASSERT_EQUAL(0, s.m.drive); TEST_ASSERT_TRUE(s.now - t0 < 4000);
}

void test_missing_end_sensor_times_out() {
    Sim s; s.lockDead = true;
    uint32_t t = s.go(BOLT_LOCKED);
    TEST_ASSERT_FALSE(s.m.reached); TEST_ASSERT_EQUAL(MF_TIMEOUT, s.m.fault);
    TEST_ASSERT_TRUE(t < 3u * (MOTOR_TIMEOUT_MS + 600));
}

void test_unplugged_motor_times_out() {
    Sim s; s.speed = 0;
    s.go(BOLT_LOCKED);
    TEST_ASSERT_FALSE(s.m.reached); TEST_ASSERT_EQUAL(MF_TIMEOUT, s.m.fault);
}

void test_both_sensors_active_never_runs() {
    Sim s; s.lockStuck = true;                   // at the open end with the lock sensor stuck
    s.go(BOLT_UNLOCKED);
    TEST_ASSERT_FALSE(s.m.reached); TEST_ASSERT_EQUAL(MF_SENSOR, s.m.fault);
    TEST_ASSERT_EQUAL(0, s.maxAttempt);
}

void test_reversal_in_mid_move() {
    Sim s; s.m.start(BOLT_LOCKED, s.now);
    for (int i = 0; i < 250; i++) s.step();
    TEST_ASSERT_TRUE(s.m.busy());
    s.go(BOLT_UNLOCKED);
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_TRUE(s.openEnd()); TEST_ASSERT_EQUAL(1, s.maxAttempt);
}

void test_start_current_is_not_a_jam() {
    Sim s; s.m.start(BOLT_LOCKED, s.now);
    uint32_t run = 0;
    while (s.m.busy()) {
        s.step();
        if (s.m.phase == LockMotor::RUN && run++ < 40) s.m.tick(false, false, true, s.now);  // 200 ms at the limit
    }
    TEST_ASSERT_TRUE(s.m.reached); TEST_ASSERT_EQUAL(1, s.maxAttempt);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_lock_and_open_stop_near_dead_centre);
    RUN_TEST(test_already_there_does_not_run);
    RUN_TEST(test_jam_one_way_succeeds_the_other_way);
    RUN_TEST(test_solid_jam_gives_up_after_three_attempts);
    RUN_TEST(test_missing_end_sensor_times_out);
    RUN_TEST(test_unplugged_motor_times_out);
    RUN_TEST(test_both_sensors_active_never_runs);
    RUN_TEST(test_reversal_in_mid_move);
    RUN_TEST(test_start_current_is_not_a_jam);
    return UNITY_END();
}
