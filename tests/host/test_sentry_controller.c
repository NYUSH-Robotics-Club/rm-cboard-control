/* Real message callbacks and cascades, simulated clock and motor service. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "chassis_controller.h"
#include "sentry_monitor.h"
#include "control_messages.h"
#include "message_center.h"
#include "motor_service.h"
#include "robot_config.h"

static RobotConfig_t robot;
static MotorConfig_t motors[10];
static SwerveChassisConfig geometry;
static uint32_t now;
static bool armed;
static int16_t output[16];
static float measured;
static MsgEvent queue[32];

uint32_t BspTime_NowMs(void) { return now; }
uint32_t BspTime_NowUs(void) { return now * 1000U; }
void BspTime_DelayMs(uint32_t ms) { now += ms; }
bool BspCan_OutputsArmed(void) { return armed; }
const RobotConfig_t *RobotConfig_Get(void) { return &robot; }
const MotorConfig_t *MotorService_GetConfig(uint8_t id)
{
    for (unsigned i = 0; i < robot.total_motor_count; ++i)
        if (motors[i].motor_id == id) return &motors[i];
    return NULL;
}
int16_t MotorDriver_GetCommandLimit(uint8_t id) { return id >= 3 ? 500 : 12000; }
RobotStatus MotorService_CommandCurrent(uint8_t id, int16_t value)
{
    assert(id >= 1 && id <= 4);
    output[id] = value;
    return ROBOT_STATUS_OK;
}
RobotStatus MotorService_CommandConfigured(uint8_t id, float target, int16_t value)
{
    assert(isfinite(target));
    return MotorService_CommandCurrent(id, value);
}
void VisionComm_SetSentryMeasuredVelocity(float x, float y, float z)
{
    measured = x;
    assert(isfinite(y) && isfinite(z));
}

static void init(void)
{
    MsgCenter_Init(queue, 32);
    ChassisApp_Init();
    memset(output, 1, sizeof(output));
}

static void feedback(unsigned omit, uint16_t a)
{
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1+i, .tick_ms = now, .speed = i ? 300 : -300, .current = 25};
        GM6020FeedbackEvent s = {.id = 3+i, .angle = i ? (uint16_t)geometry.modules[1].steer_init_ticks : a, .tick_ms = now};
        if (d.id != omit) MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
        if (s.id != omit) MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &s, sizeof(s));
    }
    MsgCenter_Dispatch();
}

static void command(bool enabled, float vx)
{
    now += 2U;
    ChassisCmd cmd = {.enabled = enabled, .vx = vx};
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &cmd, sizeof(cmd));
    MsgCenter_Dispatch();
}

static void stopped(void)
{
    const ChassisController *c = ChassisApp_GetController();
    for (unsigned id = 1; id <= 4; ++id) assert(output[id] == 0);
    assert(!c->running && !c->speed_pids[0].output && !c->current_pids[0].output);
    assert(!c->steer_pids[0].output && !c->steer_speed_pids[0].output);
}

/* Feedback in motor coordinates, before converting the opposed installations. */
static void drive_sample(ChassisCmd cmd, uint16_t a, uint16_t b, int16_t rpm_a, int16_t rpm_b)
{
    now += 2;
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1 + i, .tick_ms = now, .speed = i ? rpm_b : rpm_a};
        GM6020FeedbackEvent s = {.id = 3 + i, .tick_ms = now, .angle = i ? b : a};
        MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &s, sizeof(s));
    }
    MsgCenter_Dispatch();
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &cmd, sizeof(cmd));
    MsgCenter_Dispatch();
}

static void test_drive_pair(uint16_t a, uint16_t b)
{
    const ChassisController *c = ChassisApp_GetController();
    ChassisCmd brake = {.active_brake = true};
    for (int dir = -1; dir <= 1; dir += 2) {
        init();
        ChassisCmd cmd = {.enabled = true, .vx = dir * .45f};
        for (unsigned i = 0; i < 10; ++i) drive_sample(cmd, a, b, 0, 0);
        for (int i = 1; i <= 135; ++i) {
            int rpm = dir * (i - 1) * 20;
            drive_sample(cmd, a, b, -rpm, rpm);
            assert(fabsf(c->speed_pids[0].target + dir * i * 20) < .01f);
            assert(c->speed_pids[0].target == -c->speed_pids[1].target);
            assert(fabsf((float)output[1]) < 1000 && output[1] == -output[2]);
        }
        /* Recorded W/S reversals. In the common frame the faster wheel
         * must brake even when the mean is below the requested 2700 RPM. */
        for (int n = 0; n < 5; ++n) {
            drive_sample(cmd, a, b, dir > 0 ? -659 : 4820, dir > 0 ? 4261 : -190);
            assert(!c->speed_pids[0].iout && !c->speed_pids[1].iout);
            assert(output[1] < 0 && output[2] < 0);
            assert(fabsf((float)output[dir > 0 ? 2 : 1]) <= 6000);
        }
        for (int n = 0; n < 4; ++n) drive_sample(cmd, a, b, -dir * 2670, dir * 2710);
        assert(output[1] == -output[2]);

        /* Releasing can unload the slower wheel completely. Neither wheel
         * may be driven forward by the differential term while braking. */
        drive_sample(brake, a, b, -dir * 2700, dir * 2700);
        assert(output[1] == dir * 480 && output[2] == -dir * 480);
        for (unsigned n = 0; n < 12; ++n) {
            drive_sample(brake, a, b, -dir * 2700, dir * 2700);
            assert(output[1] == -output[2] && output[1] * dir <= 6000);
        }
        assert(output[1] == dir * 6000);
        drive_sample(brake, a, b, dir > 0 ? -298 : 1755, dir > 0 ? 1414 : -241);
        assert(output[1] * dir >= 0 && output[2] * dir <= 0);
        assert(output[1] < -output[2]);
        assert(fabsf((float)output[1]) <= 6000 && fabsf((float)output[2]) <= 6000);
        drive_sample(brake, a, b, -dir * 50, dir * 400);
        assert(output[1] == 0 && -dir * output[2] > 0 && -dir * output[2] <= 2400);
        for (int n = 0; n < 15; ++n) drive_sample(brake, a, b, -dir * 20, dir * 1500);
        assert(!output[1] && -dir * output[2] == 6000);
        drive_sample(brake, a, b, dir * 400, -dir * 400);
        assert(output[1] * dir <= 0 && output[2] * dir >= 0);
        command(false, 0);
        stopped();
    }

    /* Tick wrap must preserve dt. A late callback cannot advance more than
     * 10 ms, and a lagging feedback stream suspends only the coupling term. */
    now = UINT32_MAX - 20U;
    init();
    ChassisCmd forward = {.enabled = true, .vx = .45f};
    for (unsigned i = 0; i < 11; ++i) drive_sample(forward, a, b, 0, 0);
    assert(now == 1U && c->speed_pids[1].target == 20);
    now += 25;
    drive_sample(forward, a, b, -100, 300);
    assert(fabsf(c->speed_pids[1].target - 120) < .001f);
    now += 4;
    MotorFeedbackEvent fresh = {.id = 1, .tick_ms = now, .speed = -100};
    MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &fresh, sizeof(fresh));
    MsgCenter_Dispatch();
    command(true, .45f);
    assert(c->running && output[1] == -output[2] && output[2] != 0);
    armed = false;
    drive_sample(brake, a, b, -1000, 700);
    stopped();
    armed = true;

    /* At the spin tangent the two raw RPM signs match. Adding lateral velocity
     * requires unequal speeds, including a stationary wheel at cancellation. */
    init();
    a = (a + 2048U) % 8192U;
    b = (b + 2048U) % 8192U;
    ChassisCmd spin = {.enabled = true, .spin_mode = true, .wz = .6f};
    for (unsigned i = 0; i < 11; ++i) drive_sample(spin, a, b, 0, 0);
    assert(c->speed_pids[0].target == -20 && c->speed_pids[1].target == -20);
    drive_sample(spin, a, b, -320, -120);
    assert(output[1] >= output[2] && output[1] * output[2] >= 0);
    spin.vy = .5f;
    drive_sample(spin, a, b, -320, -120);
    assert(output[1] == 0 && c->speed_pids[1].target == -6000);
    assert(output[2] == (int16_t)c->speed_pids[1].output);
    drive_sample(brake, a, b, -320, -120);
    assert(output[1] == 1920 && output[2] == 720);
    command(false, 0);
    stopped();
}

static void test_turn_while_driving(uint16_t a, uint16_t b)
{
    const ChassisController *c = ChassisApp_GetController();
    for (int dir = -1; dir <= 1; dir += 2) {
        for (int yaw = -1; yaw <= 1; yaw += 2) {
            init();
            ChassisCmd cmd = {.enabled = true, .vx = dir * .45f};
            for (int n = 0; n < 12; ++n) drive_sample(cmd, a, b, 0, 0);
            cmd.wz = yaw * .45f;
            drive_sample(cmd, a, b, 0, 0);
            assert(g_sentry_monitor.drive_gated && !output[1] && !output[2]);
            int delta = (int)lroundf(atan2f(2250, 2700) * 8192 / 6.2831853f) * dir * yaw;
            assert(fabsf(c->steer_target_angles[0] - (a + delta)) < 1);
            assert(fabsf(c->steer_target_angles[1] - (b - delta)) < 1);
            drive_sample(cmd, a + delta, b - delta, 0, 0);
            assert(!g_sentry_monitor.drive_gated && -dir * output[1] > 0 && dir * output[2] > 0);
            cmd.wz = 0;
            drive_sample(cmd, a + delta, b - delta, 0, 0);
            assert(g_sentry_monitor.drive_gated && !output[1] && !output[2]);
            drive_sample(cmd, a, b, 0, 0);
            assert(!g_sentry_monitor.drive_gated && output[1] && output[2]);
        }
    }
}

static void test_rolling_reversal(uint16_t a, uint16_t b)
{
    const ChassisController *c = ChassisApp_GetController();
    for (int dir = -1; dir <= 1; dir += 2) {
        init();
        ChassisCmd go = {.enabled = true, .vx = dir * .45f};
        ChassisCmd reverse = {.enabled = true, .vx = -go.vx};
        ChassisCmd brake = {.active_brake = true};
        for (int n = 0; n < 12; ++n) drive_sample(go, a, b, -dir * 2700, dir * 2700);
        drive_sample(brake, a, b, -dir * 2600, dir * 2600);
        /* Real callbacks are about 5 ms apart. On a rapid key change one
         * wheel has stopped while the other still rolls in the old direction. */
        for (int n = 0; n < 20; ++n) {
            now += 3;
            drive_sample(reverse, a, b, -dir * 1400, dir * 20);
            assert(!c->speed_pids[0].target && !c->speed_pids[1].target);
            assert(dir * output[1] > 0 && dir * output[1] <= 6000 && !output[2]);
        }
        /* Even if the fast wheel crosses zero first, don't release the
         * brake latch until both feedback samples are fresh and slow. */
        drive_sample(reverse, a, b, dir * 200, 0);
        assert(!c->speed_pids[0].target && dir * output[1] < 0 && !output[2]);
        now += 6;
        command(true, -go.vx);
        assert(!c->speed_pids[0].target && !c->speed_pids[1].target);
        now += 3;
        drive_sample(reverse, a, b, 0, 0);
        assert(fabsf(c->speed_pids[0].target - dir * 50) < .001f);
        assert(c->speed_pids[0].target == -c->speed_pids[1].target);
        assert(dir * output[1] > 0 && output[1] == -output[2]);
        drive_sample(go, a, b, dir * 300, -dir * 300);
        armed = false;
        drive_sample(go, a, b, dir * 300, -dir * 300);
        stopped();
        armed = true;
    }
}

int main(void)
{
    robot = g_robot_config_sentry_swerve;
    geometry = *robot.swerve;
    robot.swerve = &geometry;
    memcpy(motors, robot.motor_configs, sizeof(motors));
    robot.motor_configs = motors;
    motors[0].pid_inner = (PIDParams_t){1, 0, 0, 5000, 0};
    init();
    Sentry_WaitForSteerAlignment();
    assert(now == 0);
    armed = true;
    const ChassisController *c = ChassisApp_GetController();
    const uint16_t a0 = (uint16_t)geometry.modules[0].steer_init_ticks;
    const uint16_t b0 = (uint16_t)geometry.modules[1].steer_init_ticks;
    const uint16_t a_far = (uint16_t)((a0 + 6916U) % 8192U); /* -1276 ticks (~-56 deg) */
    /* The two co-directed mechanical poses differ by a joint half turn.
     * Both must inhibit propulsion even after startup alignment completed. */
    for (unsigned pose = 0; pose < 2; ++pose) {
        init();
        feedback(0, a0);
        for (unsigned n = 0; n < 11; ++n) command(true, 1);
        assert(output[1] < 0 && output[2] > 0);
        feedback(0, pose ? 1047 : 5143);
        GM6020FeedbackEvent b = {.id = 4, .angle = pose ? 6500 : 2404, .tick_ms = now};
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &b, sizeof(b));
        MsgCenter_Dispatch();
        command(true, 1);
        assert(g_sentry_monitor.drive_gated && !output[1] && !output[2]);
        assert(output[3] || output[4]);
        assert(remainderf(c->steer_target_angles[1] - c->steer_target_angles[0] - 1357, 8192) == 0);
    }
    for (unsigned missing = 1; missing <= 4; ++missing) {
        init();
        feedback(missing, a_far);
        command(true, 1);
        stopped();
        feedback(0, a_far);
        command(false, 1);
        stopped();
        command(true, 1);
        assert(output[1] == 0 && output[2] == 0 && output[3] == 500);
        assert(c->steer_pids[0].target == 0);
        assert(fabsf(c->steer_pids[0].actual + 38 * 8192.0f / 360) < .01f);
        for (unsigned i = 0; i < 10; ++i) {
            feedback(0, a0);
            command(true, 1);
            assert(!output[1] && !output[2]);
        }
        command(true, 1);
        assert(output[1] < 0 && output[2] > 0 && c->current_loop_enabled[0]);
        assert(g_sentry_monitor.magic == 0x53454E4DU && !(g_sentry_monitor.seq & 1U));
        assert(g_sentry_monitor.align_state == 2 && !g_sentry_monitor.drive_gated);
        /* Restart from the common measured rolling speed, then 20 RPM per 2 ms. */
        assert(c->speed_pids[0].target == -320 && c->speed_pids[1].target == 320);
        for (unsigned step = 0; step < 290; ++step) {
            feedback(0, a0);
            command(true, 1);
        }
        assert(c->speed_pids[0].target == -6000.0f && c->speed_pids[1].target == 6000.0f);
        /* A is 683 ticks (~30 degrees) off target. B remains aligned. */
        feedback(0, (uint16_t)((a0 + 8192U - 683U) % 8192U));
        command(true, 1);
        assert(g_sentry_monitor.drive_gated && !output[1] && !output[2]);
        GM6020FeedbackEvent b = {.id = 4, .angle = b0 - 300U, .tick_ms = now};
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &b, sizeof(b));
        MsgCenter_Dispatch();
        command(true, 1);
        assert(g_sentry_monitor.drive_gated && !output[1] && !output[2]);
        assert(c->steer_speed_pids[0].target > 0 && c->steer_speed_pids[1].target == 0);
        /* Equal errors retain the common heading, so cosine scaling can resume. */
        b.angle = b0 - 683U;
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &b, sizeof(b));
        MsgCenter_Dispatch();
        command(true, 1);
        assert(fabsf(c->speed_pids[0].target / -320.0f - .8660254f) < .0002f);
        assert(c->speed_pids[1].target == -c->speed_pids[0].target && !g_sentry_monitor.drive_gated);
        assert(g_sentry_monitor.drive_target_rpm[0] == (int16_t)c->speed_pids[0].target);
        feedback(0, a0);
        /* Only module B is off target. Both drives stop before the steering slew clamp. */
        b.angle = (uint16_t)((b0 + 8192U - 1430U) % 8192U);
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &b, sizeof(b));
        MsgCenter_Dispatch();
        command(true, 1);
        assert(!output[1] && !output[2] && output[4] && g_sentry_monitor.drive_gated);
        assert(g_sentry_monitor.steer_error_deg[1] > 45 && !c->current_pids[0].output);
        assert(!c->target_speeds[0] && !c->target_speeds[1]);
        assert(!c->speed_pids[0].target && !c->speed_pids[1].target);
        feedback(0, a0);
        command(true, 1);
        assert(output[1] && output[2]);
        assert(c->current_pids[0].actual == 25 && fabsf(measured - .05f) < .001f);
        command(true, -1);
        assert(!c->speed_pids[0].target && !c->speed_pids[1].target);
        assert(output[1] >= 0 && output[2] < 0);
        ChassisCmd reverse = {.enabled = true, .vx = -1};
        for (unsigned step = 0; step < 12; ++step) {
            drive_sample(reverse, a0, b0, -300, 0);
            assert(!c->speed_pids[0].target && !c->speed_pids[1].target);
            assert(output[1] > 0 && output[2] == 0);
        }
        for (unsigned step = 0; step < 301; ++step)
            drive_sample(reverse, a0, b0, 0, 0);
        assert(c->speed_pids[0].target == 6000.0f && c->speed_pids[1].target == -6000.0f);
        assert(output[1] > 0 && output[2] < 0);
        command(true, 0);
        assert(!output[1] && !output[2] && !c->current_pids[0].output);
        now += 101;
        feedback(missing, a0);
        command(true, 1);
        stopped();
        assert(measured == 0);
    }
    feedback(0, a_far);
    command(true, 1);
    now += geometry.steer_alignment_timeout_ms;
    feedback(0, a_far);
    command(true, 1);
    stopped();
    assert(g_sentry_monitor.align_state == 3);
    feedback(0, a0);
    for (unsigned i = 0; i < 12; ++i) command(true, 1);
    stopped();
    assert(g_sentry_monitor.align_state == 3);
    command(false, 0);
    assert(g_sentry_monitor.align_state == 0);
    for (unsigned i = 0; i < 11; ++i) command(true, 1);
    assert(output[2] > 0);
    armed = false;
    command(true, 1);
    stopped();
    armed = true;
    command(true, 1);
    assert(!output[1] && !output[2] && g_sentry_monitor.align_state == 1);
    /* Stopping and issuing a new direction aligns directly to the new target
     * from the held wheel angle without returning to steer_init_ticks first. */
    command(false, 0);
    stopped();
    const uint16_t a_strafe = (uint16_t)((a0 + 8192U - 2048U) % 8192U);
    const uint16_t b_strafe = (uint16_t)((b0 + 8192U - 2048U) % 8192U);
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1 + i, .tick_ms = now, .speed = 0, .current = 0};
        GM6020FeedbackEvent s = {.id = 3 + i, .angle = i ? b_strafe : a_strafe, .tick_ms = now};
        MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &s, sizeof(s));
    }
    MsgCenter_Dispatch();
    ChassisCmd strafe = {.enabled = true, .vy = 1.0f};
    for (unsigned k = 0; k < 11; ++k) {
        now += 2U;
        MsgCenter_Publish(TOPIC_CHASSIS_CMD, &strafe, sizeof(strafe));
        MsgCenter_Dispatch();
        assert(fabsf(remainderf(c->steer_target_angles[0] - a_strafe, 8192.0f)) < 1.0f);
        assert(fabsf(remainderf(c->steer_target_angles[1] - b_strafe, 8192.0f)) < 1.0f);
    }
    assert(g_sentry_monitor.align_state == 2 && output[1] < 0 && output[2] > 0);
    /* Active zero-RPM braking on armed neutral release (enabled=false, active_brake=true):
     * opposes spinning wheels with pure proportional brake current, holds steer angles,
     * drops to zero after settling <= 80 RPM for 40 ms, and immediately zeroes on disarm. */
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1 + i, .tick_ms = now, .speed = 1200, .current = 0};
        GM6020FeedbackEvent s = {.id = 3 + i, .angle = i ? b_strafe : a_strafe, .tick_ms = now};
        MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &s, sizeof(s));
    }
    MsgCenter_Dispatch();
    now += 2U;
    ChassisCmd brake_cmd = {.enabled = false, .active_brake = true};
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &brake_cmd, sizeof(brake_cmd));
    MsgCenter_Dispatch();
    assert(output[1] < 0 && output[2] < 0);
    assert(fabsf(remainderf(c->steer_target_angles[0] - a_strafe, 8192.0f)) < 1.0f);
    /* Hard disarm (active_brake=false) immediately cuts braking current to 0. */
    command(false, 0);
    stopped();
    GM6020FeedbackEvent lag = {.id = 4, .angle = b_strafe + 60U, .tick_ms = now};
    MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &lag, sizeof(lag));
    MsgCenter_Dispatch();
    /* Re-enter active brake and verify automatic settle cut-off after 40 ms at <= 80 RPM. */
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &brake_cmd, sizeof(brake_cmd));
    MsgCenter_Dispatch();
    assert(output[1] < 0 && output[2] < 0);
    assert(c->steer_target_angles[0] == a_strafe + 30 && c->steer_target_angles[1] == b_strafe + 30);
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1 + i, .tick_ms = now, .speed = 10, .current = 0};
        MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
    }
    MsgCenter_Dispatch();
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &brake_cmd, sizeof(brake_cmd));
    MsgCenter_Dispatch();
    assert(output[1] == 0 && output[2] == 0); /* Inside stop deadband while settling (< 40 ms). */
    now += 45U;
    for (unsigned i = 0; i < 2; ++i) {
        MotorFeedbackEvent d = {.id = 1 + i, .tick_ms = now, .speed = 10, .current = 0};
        GM6020FeedbackEvent s = {.id = 3 + i, .angle = i ? b_strafe : a_strafe, .tick_ms = now};
        MsgCenter_Publish(TOPIC_MOTOR_FEEDBACK, &d, sizeof(d));
        MsgCenter_Publish(TOPIC_GM6020_FEEDBACK, &s, sizeof(s));
    }
    MsgCenter_Dispatch();
    MsgCenter_Publish(TOPIC_CHASSIS_CMD, &brake_cmd, sizeof(brake_cmd));
    MsgCenter_Dispatch();
    stopped();
    motors[0].pid_inner = (PIDParams_t){0};
    test_drive_pair(a0, b0);
    test_turn_while_driving(a0, b0);
    test_rolling_reversal(a0, b0);
    geometry.drive_sync_pid.kp = NAN;
    init();
    feedback(0, a0);
    command(true, 1);
    stopped();
    geometry = *g_robot_config_sentry_swerve.swerve;
    assert(motors[2].motor_id == geometry.modules[0].steer_motor_id);
    motors[2].direction = -1;
    init();
    feedback(0, 8000);
    command(true, 1);
    stopped();
    motors[2].direction = 1;
    geometry.modules[0].drive_motor_id = 7;
    init();
    Sentry_WaitForSteerAlignment();
    command(true, 1);
    stopped();
    geometry = *g_robot_config_sentry_swerve.swerve;
    motors[0].pid_inner.output_max = NAN;
    init();
    command(true, 1);
    stopped();
    puts("sentry controller: PASS");
}
