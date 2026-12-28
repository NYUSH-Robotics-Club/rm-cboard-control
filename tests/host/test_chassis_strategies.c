/* Synthetic omni geometry and the configured two-module sentry. */
#include <assert.h>
#include <math.h>
#include <string.h>
#include "chassis_strategy.h"
#include "sentry_swerve.h"

static OmniChassisConfig fixture(void)
{
    const float c = 0.70710678118655f;
    OmniChassisConfig g = {
        .configured = 1, .max_translation_mps = 1, .max_rotation_radps = 1,
        .wheels = {
            {3,  .2f,  .3f, c, -c, .05f, 10},
            {2,  .2f, -.3f, c,  c, .05f, 10},
            {1, -.2f, -.3f, c, -c, .05f, 10},
            {4, -.2f,  .3f, c,  c, .05f, 10},
        }
    };
    return g;
}
static void near(float a, float b) { assert(fabsf(a-b) < 0.002f); }
static void expect_zero(const ChassisKinematicsOutput *o)
{
    assert(o->drive_count == 0 && o->steer_count == 0);
    for (unsigned i=0; i<4; ++i) near(o->drive_speed[i], 0);
}
static void test_paired_steering(void)
{
    const SwerveChassisConfig *cfg = g_robot_config_sentry_swerve.swerve;
    const ChassisStrategy *strategy = SwerveChassisStrategy_Get();
    const float a = cfg->modules[0].steer_init_ticks, b = cfg->modules[1].steer_init_ticks;
    assert(a == 5143 && b == 6500);
    ChassisKinematicsInput in = {.swerve = cfg, .max_drive_speed = cfg->drive_max_rpm,
        .steer_feedback_valid = {true, true}, .steer_current_ticks = {5143, 2404}};
    ChassisKinematicsOutput out;
    /* Start with co-directed eccentricities, sweep both encoder wraps, then
     * alternate spin and translation across the independent flip boundary. */
    for (int i = 0; i < 1080; ++i) {
        float angle = (float)i * 0.01745329252f;
        in.vx = .5f * cosf(angle);
        in.vy = .5f * sinf(angle);
        in.spin_mode = i >= 720;
        in.wz = i < 360 ? 0 : (i % 2 ? .6f : -.6f);
        assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
        bool paired = !in.wz || fabsf(in.vx) <= 1e-6f;
        if (paired) near(remainderf(out.steer_angle[1] - out.steer_angle[0] - 1357, 8192), 0);
        float x, y, z;
        assert(SwerveChassis_EstimateBodyVelocity(cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
        near(x, in.vx); near(y, in.vy);
        near(z, in.wz);
        for (unsigned j = 0; j < 2; ++j)
            in.steer_current_ticks[j] = fmodf(out.steer_angle[j] + (j ? 8191 : 1), 8192);
    }
    /* At exactly cancelling lateral and spin speeds one wheel is stationary. */
    in.vx = 0; in.vy = .5f; in.wz = .6f;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], 0);
    near(fabsf(out.drive_speed[1]), 6000);
    near(remainderf((out.steer_angle[0] - a) - (out.steer_angle[1] - b), 8192), 0);
}

static void test_swerve(void)
{
    SwerveChassisConfig cfg = *g_robot_config_sentry_swerve.swerve;
    assert(cfg.enable_spin_translate_mix && cfg.drive_max_rpm == 6000.0f && cfg.spin_drive_rpm == 5000.0f);
    cfg.drive_max_rpm = 3000.0f;           /* Synthetic speed bounds for legacy unit checks below. */
    cfg.spin_drive_rpm = 2500.0f;
    cfg.enable_spin_translate_mix = false; /* Exercise non-mix path before enabling mix below. */
    cfg.spin_translate_scale = 0.55f;      /* Preserve legacy synthetic mix arithmetic below. */
    cfg.steer_ccw_sign = 1;
    cfg.modules[0].steer_init_ticks = 1084.0f;
    cfg.modules[1].steer_init_ticks = 6530.0f;
    ChassisKinematicsInput in = {.swerve = &cfg, .max_drive_speed = 3000};
    ChassisKinematicsOutput out;
    const ChassisStrategy *strategy = SwerveChassisStrategy_Get();
    assert(strategy->implemented && !strcmp(strategy->name, "sentry-diagonal-swerve"));
    in.vx = .079f;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(out.drive_count == 2 && out.steer_count == 2);
    near(out.drive_speed[0], 0); near(out.steer_angle[1], 6530);
    /* Zero speed holds the circular midpoint of the two relative headings. */
    in.steer_feedback_valid[0] = true; in.steer_current_ticks[0] = 3333;
    in.steer_feedback_valid[1] = true; in.steer_current_ticks[1] = 7777;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], 0); near(out.steer_angle[0], 1084 + 1748); near(out.steer_angle[1], 86);
    in.steer_feedback_valid[0] = false; in.steer_feedback_valid[1] = false;
    in.vx = -1;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[1], -3000); near(out.steer_angle[0], 1084);
    /* Opposite feedback must never cause a single-module flip. */
    in.steer_feedback_valid[0] = true;
    in.steer_current_ticks[0] = 5180;
    in.steer_feedback_valid[1] = true;
    in.steer_current_ticks[1] = 6530;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], 3000); near(out.steer_angle[0], 5180);
    near(out.drive_speed[1], 3000); near(out.steer_angle[1], 2434);
    /* Both modules take the same relative tangent, with opposite rolling speeds. */
    in.vx = 0; in.vy = 0; in.wz = 1;
    in.steer_current_ticks[0] = (float)((1084 + 2048 + 4096) % 8192);
    in.steer_current_ticks[1] = (float)((6530 - 2048) % 8192);
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.steer_angle[0], (float)((1084 + 2048 + 4096) % 8192));
    near(out.drive_speed[0], -2500);
    near(out.steer_angle[1], (float)((6530 - 2048) % 8192));
    near(out.drive_speed[1], 2500);
    in.wz = 0;
    in.steer_feedback_valid[0] = false; in.steer_feedback_valid[1] = false;
    in.vx = 0; in.vy = 1;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.steer_angle[0], 3132); near(out.steer_angle[1], 386);
    float x, y, z;
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, 1); near(z, 0);
    in.wz = -2;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], -2500); near(out.steer_angle[1], 386);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, 0); near(z, -1);
    in.spin_mode = true;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], 3000);
    in.vy = .15f;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], -2500);
    cfg.enable_spin_translate_mix = true;
    in.vx = 0; in.vy = 0; in.wz = 1;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.steer_angle[0], 1084 + 2048); near(out.steer_angle[1], 386);
    near(out.drive_speed[0], 2500); near(out.drive_speed[1], -2500);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, 0); near(z, 1);

    in.spin_mode = false; /* External yaw also mixes when explicitly enabled. */
    /* Lateral translation adds to A's tangent and opposes B's. */
    in.vy = 1; in.max_drive_speed = 1000;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    near(fabsf(out.drive_speed[0]), 1000); near(fabsf(out.drive_speed[1]), 850000.0f / 4150);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, .55f * 1000 / 4150); near(z, 1000.0f / 4150);

    /* SPIN caps spin RPM to preserve translation headroom while still mixing
     * spin and longitudinal translation. Manual steering preserves the raw twist ratio. */
    cfg.spin_translate_scale = 1.0f;
    in.spin_mode = true; in.vx = 0.6f; in.vy = 0; in.wz = 1.0f; in.max_drive_speed = 3000;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    float spin_cap = (1.0f - 0.6f) * 3000.0f; /* 1200 RPM spin budget */
    near(x, 0.6f); near(y, 0.0f); near(z, spin_cap / 2500.0f);
    in.spin_mode = false;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    float scale = 3000 / hypotf(1800, 2500);
    near(x, .6f * scale); near(y, 0); near(z, scale);
    cfg.spin_translate_scale = 0.55f;

    /* A reversed target adds a full turn and can round up to 16384. */
    cfg.modules[0].steer_init_ticks = nextafterf(8192.0f, 0.0f);
    in.spin_mode = false; in.vx = -1; in.vy = 0; in.wz = 0;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(out.steer_angle[0] >= 0 && out.steer_angle[0] < 8192);
    cfg = *g_robot_config_sentry_swerve.swerve;
    in.max_drive_speed = cfg.drive_max_rpm;
    in.spin_mode = false; in.vx = 0; in.vy = 1; in.wz = 0;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, 1); near(z, 0);
    in.vy = 0; in.wz = 1;
    assert(strategy->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(SwerveChassis_EstimateBodyVelocity(&cfg, out.drive_speed, out.steer_angle, &x, &y, &z));
    near(x, 0); near(y, 0); near(z, 1);
    in.steer_feedback_valid[1] = true;
    in.steer_current_ticks[1] = INFINITY;
    assert(strategy->compute(&in, &out) != ROBOT_STATUS_OK); expect_zero(&out);
    in.steer_feedback_valid[1] = false;
    in.vx = NAN;
    assert(strategy->compute(&in, &out) != ROBOT_STATUS_OK); expect_zero(&out);
    in.vx = 1;
    for (unsigned i = 0; i < 9; ++i) {
        cfg = *g_robot_config_sentry_swerve.swerve;
        switch (i) {
            case 0: cfg.modules[1].steer_motor_id = cfg.modules[0].drive_motor_id; break;
            case 1: cfg.modules[0].steer_init_ticks = 8192; break;
            case 2: cfg.modules[1].spin_drive_sign = 0; break;
            case 3: cfg.steer_ccw_sign = 2; break;
            case 4: cfg.spin_drive_rpm = NAN; break;
            case 5: cfg.steer_alignment_timeout_ms = 0; break;
            case 6: cfg.steer_drive_gate_deg = cfg.steer_deadband_deg; break;
            case 7: cfg.steer_drive_gate_deg = NAN; break;
            case 8: cfg.steer_drive_gate_deg = 181; break;
        }
        assert(strategy->compute(&in, &out) != ROBOT_STATUS_OK); expect_zero(&out);
    }
}

int main(void)
{
    test_swerve();
    test_paired_steering();
    const ChassisStrategy *mecanum = MecanumChassisStrategy_Get();
    ChassisKinematicsInput in = {.vx=1, .max_drive_speed=100};
    ChassisKinematicsOutput out;
    assert(mecanum->implemented);
    assert(mecanum->compute(&in, &out) == ROBOT_STATUS_OK);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], 50);
    const ChassisStrategy *swerve = SwerveChassisStrategy_Get();
    assert(swerve->execution == CHASSIS_EXECUTION_KINEMATICS);
    assert(swerve->compute(&in, &out) == ROBOT_STATUS_NOT_READY);
    const ChassisStrategy *omni = OmniChassisStrategy_Get();
    assert(omni->implemented && omni->execution == CHASSIS_EXECUTION_KINEMATICS);
    assert(omni->compute(&in, &out) == ROBOT_STATUS_NOT_READY);
    expect_zero(&out);

    OmniChassisConfig g = fixture();
    in.omni = &g; in.max_drive_speed = 10000;
    /* Independent circumference calculation: projection 1/sqrt(2) m/s,
     * wheel circumference pi*0.1 m, ten rotor turns per wheel turn.
     */
    const float n = (1.0f/sqrtf(2.0f)) / (3.14159265358979f*.1f) * 60 * 10;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    assert(out.drive_count == 4 && out.steer_count == 0);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], n);
    in.vx=0; in.vy=1;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], -n); near(out.drive_speed[1], n);
    near(out.drive_speed[2], -n); near(out.drive_speed[3], n);
    in.vy=0; in.wz=1;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], -.5f*n); near(out.drive_speed[1], .5f*n);
    near(out.drive_speed[2], .5f*n); near(out.drive_speed[3], -.5f*n);
    in.vx=.3f; in.vy=-.4f; in.wz=.5f;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    float expected[4] = {.45f*n, .15f*n, .95f*n, -.35f*n};
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], expected[i]);
    in.max_drive_speed = 200;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], expected[i]*200/(.95f*n));

    in.max_drive_speed=10000; in.vx=-.3f; in.vy=.4f; in.wz=-.5f;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], -expected[i]);
    in.vx=1; in.vy=1; in.wz=0; /* Diagonal translation has the same 1 m/s cap. */
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], 0); near(out.drive_speed[1], sqrtf(2)*n);
    in.vx=0; in.vy=0; in.wz=0;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], 0);

    in.vx=1; g.wheels[0].radius_m *= 2;
    g.wheels[1].reduction_ratio *= 2;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], n/2); near(out.drive_speed[1], 2*n);
    OmniWheelConfig tmp=g.wheels[0]; g.wheels[0]=g.wheels[2]; g.wheels[2]=tmp;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    near(out.drive_speed[0], n); near(out.drive_speed[2], n/2);
    in.max_drive_speed=0;
    assert(omni->compute(&in, &out) == ROBOT_STATUS_OK);
    for (unsigned i=0; i<4; ++i) near(out.drive_speed[i], 0);
    in.max_drive_speed=10000;

    /* Every rejection must clear a previously nonzero output. */
    for (unsigned bad=0; bad<11; ++bad) {
        g=fixture(); in.vx=1;
        switch (bad) {
        case 0: g.wheels[0].radius_m=0; break;
        case 1: g.wheels[2].reduction_ratio=-1; break;
        case 2: g.wheels[0].drive_x=0; break;
        case 3: g.wheels[1].motor_id=g.wheels[0].motor_id; break;
        case 4: in.vx=NAN; break;
        case 5: g.wheels[3].y_m=INFINITY; break;
        case 6: g.max_translation_mps=0; break;
        case 7: g.max_rotation_radps=NAN; break;
        case 8:
            for (unsigned i=0;i<4;++i) {g.wheels[i].drive_x=1; g.wheels[i].drive_y=0;}
            break; /* No sideways DOF. */
        case 9:
            for (unsigned i=0;i<4;++i) {g.wheels[i].x_m=0; g.wheels[i].y_m=0;}
            break; /* No rotational DOF. */
        case 10: g.wheels[0].radius_m=1e-38f; break; /* Reject RPM overflow. */
        }
        memset(&out, 0x5a, sizeof(out));
        assert(omni->compute(&in, &out) == ROBOT_STATUS_INVALID_ARGUMENT);
        expect_zero(&out);
    }
    g=fixture(); g.configured=0;
    assert(omni->compute(&in,&out)==ROBOT_STATUS_NOT_READY); expect_zero(&out);
    assert(omni->compute(NULL,&out)==ROBOT_STATUS_INVALID_ARGUMENT); expect_zero(&out);
    assert(omni->compute(&in,NULL)==ROBOT_STATUS_INVALID_ARGUMENT);
    return 0;
}
