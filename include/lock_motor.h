#pragma once
#include <stdint.h>
#include "lock_logic.h"

// =====================================================================
// Runs the lock gearmotor from one end of travel to the other. Plain C++
// with no Arduino calls, so it is unit tested on a PC (test/test_lock_motor).
//
// The motor turns a crank by half a turn, and a full turn has no hard stop,
// so either direction reaches either end. After a jam the next attempt goes
// the other way round.
// =====================================================================
#define MOTOR_WARMUP_MS    70     // end sensors sample at 20 Hz after power-on
#define MOTOR_OVERRUN_MS   400    // keep running this long after the end sensor
                                  // switches, to stop near dead centre: TUNE on the real lock
#define MOTOR_TIMEOUT_MS   5000   // per attempt; half a turn should take about 2.5 s
#define MOTOR_INRUSH_MS    300    // ignore the current this long after starting
#define MOTOR_JAM_MS       300    // at the current limit this long = jammed
#define MOTOR_BRAKE_MS     150
#define MOTOR_PAUSE_MS     300    // between attempts
#define MOTOR_ATTEMPTS     3

enum MotorFault : uint8_t { MF_NONE = 0, MF_SENSOR, MF_JAM, MF_TIMEOUT };

struct LockMotor {
    enum Phase : uint8_t { IDLE, WARMUP, RUN, OVERRUN, BRAKE, PAUSE };

    Phase      phase     = IDLE;
    BoltPos    target    = BOLT_UNKNOWN;
    MotorFault fault     = MF_NONE;    // why the last attempt or move failed
    bool       reached   = false;      // the last move got to its target
    uint8_t    attempt   = 0;

    // Outputs. drive: +1 / -1 = run, 0 = off (or brake, when brake is set)
    int8_t     drive     = 0;
    bool       brake     = false;

    bool busy() const { return phase != IDLE; }

    // Also valid in the middle of a move: the new target replaces the old one.
    void start(BoltPos to, uint32_t now) {
        target = to; fault = MF_NONE; reached = false; attempt = 0;
        dir = (to == BOLT_LOCKED) ? 1 : -1;
        enter(WARMUP, now);
    }

    void stop() { phase = IDLE; drive = 0; brake = false; reached = false; }

    // Call every few ms. lockEnd / openEnd: that end sensor is active.
    // atLimit: the motor current is at the driver's limit.
    void tick(bool lockEnd, bool openEnd, bool atLimit, uint32_t now) {
        if (phase == IDLE) return;
        uint32_t t  = now - since;
        bool atEnd  = (target == BOLT_LOCKED) ? lockEnd : openEnd;
        bool broken = lockEnd && openEnd;          // cannot happen: one magnet

        if (!atLimit) limitSince = now;
        endTicks = atEnd ? (endTicks < 255 ? endTicks + 1 : 255) : 0;

        switch (phase) {
        case WARMUP:
            if (t < MOTOR_WARMUP_MS) break;
            if (broken) { finish(false, MF_SENSOR); break; }
            if (atEnd)  { finish(true, MF_NONE);    break; }
            run(now);
            break;

        case RUN:
            if (broken)                                    failAttempt(MF_SENSOR, now);
            else if (endTicks >= 2)                        enter(OVERRUN, now);
            else if (t >= MOTOR_INRUSH_MS &&
                     now - limitSince >= MOTOR_JAM_MS)     failAttempt(MF_JAM, now);
            else if (t >= MOTOR_TIMEOUT_MS)                failAttempt(MF_TIMEOUT, now);
            break;

        case OVERRUN:
            // Blocked this close to the end is good enough, stop pushing
            if (t >= MOTOR_OVERRUN_MS || (t >= 100 && now - limitSince >= 100)) enter(BRAKE, now);
            break;

        case BRAKE:
            if (t < MOTOR_BRAKE_MS) break;
            if (!failed && atEnd && !broken) { finish(true, MF_NONE); break; }
            if (!failed) fault = MF_TIMEOUT;               // ran past the end
            if (attempt >= MOTOR_ATTEMPTS || fault == MF_SENSOR) { finish(false, fault); break; }
            enter(PAUSE, now);
            break;

        case PAUSE:
            if (t < MOTOR_PAUSE_MS) break;
            dir = -dir;
            run(now);
            break;

        default: break;
        }
    }

private:
    int8_t   dir        = 1;
    uint8_t  endTicks   = 0;
    bool     failed     = false;
    uint32_t since      = 0;
    uint32_t limitSince = 0;

    void enter(Phase p, uint32_t now) {
        phase = p; since = now; limitSince = now;
        drive = (p == RUN || p == OVERRUN) ? dir : 0;
        brake = (p == BRAKE);
    }
    void run(uint32_t now) { attempt++; failed = false; endTicks = 0; enter(RUN, now); }
    void failAttempt(MotorFault f, uint32_t now) { fault = f; failed = true; enter(BRAKE, now); }
    void finish(bool ok, MotorFault f) { phase = IDLE; drive = 0; brake = false; reached = ok; fault = f; }
};
