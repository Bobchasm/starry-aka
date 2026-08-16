// Host-only regression tests for target locking and the hybrid far/mid-range
// steering policy. Include the application translation unit so these tests use
// the exact decision helpers compiled into the Starry binary.

#define main tennis_application_main
#include "../tennis.cpp"
#undef main

#include <cstdio>
#include <vector>

namespace {

detection ball(float x, float y, float w, float h, float score = 0.95f)
{
    detection det{};
    det.bbox = box{x, y, w, h};
    det.score = score;
    return det;
}

bool expect(bool condition, const char* text)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", text);
    return false;
}

ContinuousTrackCommand track_command(float area, int bottom_y, int offset)
{
    return compute_continuous_track_command(
        area, bottom_y, area, bottom_y, offset);
}

} // namespace

int main()
{
    bool ok = true;
    RobotState robot;

    ok &= expect(validate_live_control_config(),
                 "default hybrid configuration must pass safety validation");
    ok &= expect(ACTION_CONF_THRESH >= TRACK_CONF_THRESH,
                 "grab confidence gate must not be weaker than tracking");

    std::vector<detection> frame{
        ball(210, 280, 100, 100),
        ball(350, 250, 70, 70),
    };
    BallSelection selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index == 0 && !selected.ready,
                 "first candidate frame must not move the chassis");

    frame[0] = ball(220, 285, 110, 110);
    frame[1] = ball(340, 250, 160, 160);
    selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index == 0 && selected.ready &&
                     robot.ball_target_locked,
                 "nearby larger ball must not steal provisional acquisition");

    // A different ball becomes much larger, but it is outside the lock gate.
    // The controller must stay on the already selected ball.
    frame[0] = ball(232, 292, 120, 120);
    frame[1] = ball(520, 250, 190, 190);
    selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index == 0 && selected.ready,
                 "larger unrelated ball must not steal the target lock");

    // Once the target is near, an impostor inside the far gate but outside the
    // narrower near gate must not silently inherit the lock.
    robot.status = STATUS_PRE_GRAB;
    std::vector<detection> near_impostor{
        ball(robot.ball_target_x + TARGET_NEAR_LOCK_RADIUS_PX + 10,
             robot.ball_target_y, 125, 125),
    };
    selected = select_locked_ball(robot, near_impostor);
    ok &= expect(selected.index < 0 && selected.lock_held_without_match &&
                     robot.ball_target_locked,
                 "near target must not switch to a neighbouring ball");

    // Restore the real target, then present two similarly plausible matches.
    frame = {ball(robot.ball_target_x, robot.ball_target_y, 122, 122)};
    selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index == 0 && selected.ready,
                 "real near target must reacquire inside the sticky gate");
    frame = {
        ball(robot.ball_target_x - 12, robot.ball_target_y, 124, 124),
        ball(robot.ball_target_x + 12, robot.ball_target_y, 124, 124),
    };
    selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index < 0 && selected.ambiguous_match &&
                     selected.lock_held_without_match,
                 "ambiguous multi-ball association must hold the chassis");

    frame = {ball(robot.ball_target_x, robot.ball_target_y, 124, 124)};
    selected = select_locked_ball(robot, frame);
    ok &= expect(selected.index == 0 && selected.ready,
                 "unambiguous target must resume the existing lock");

    std::vector<detection> empty;
    for (int i = 0; i < TARGET_LOCK_LOST_FRAMES; ++i) {
        selected = select_locked_ball(robot, empty);
        ok &= expect(selected.index < 0 && selected.lock_held_without_match &&
                         robot.ball_target_locked,
                     "brief target loss must preserve identity while stopped");
    }
    selected = select_locked_ball(robot, empty);
    ok &= expect(!robot.ball_target_locked &&
                     !selected.lock_held_without_match,
                 "target lock must eventually release after sustained loss");

    ContinuousTrackCommand command =
        track_command(0.05f, TRACK_CONTINUOUS_SLOW_BOTTOM_Y, 0);
    ok &= expect(command.left == command.right && command.left > 0,
                 "centered far target must drive straight");

    command = track_command(0.10f, TRACK_CONTINUOUS_SLOW_BOTTOM_Y, -100);
    ok &= expect(command.left >= 0 && command.left < command.right,
                 "moderate left offset must produce a forward left arc");
    ok &= expect(command.right <= TRACK_CONTINUOUS_MAX_SPEED,
                 "arc command must respect the configured maximum speed");

    command = track_command(0.10f, TRACK_CONTINUOUS_SLOW_BOTTOM_Y, 100);
    ok &= expect(command.right >= 0 && command.right < command.left,
                 "moderate right offset must produce a forward right arc");

    command = track_command(0.10f, TRACK_CONTINUOUS_SLOW_BOTTOM_Y,
                            TRACK_CONTINUOUS_MAX_OFFSET + 1);
    ok &= expect(command.left == 0 && command.right == 0,
                 "large offset must be rejected by continuous control");

    ok &= expect(continuous_tracking_allowed(
                     0.10f, 300, 0.10f, 300,
                     TRACK_CONTINUOUS_MAX_OFFSET),
                 "aligned far target must permit continuous drive");
    ok &= expect(!continuous_tracking_allowed(
                     0.10f, 300, 0.10f, 300,
                     TRACK_CONTINUOUS_MAX_OFFSET + 1),
                 "large heading error must force stopped pulse alignment");
    ok &= expect(!continuous_tracking_allowed(
                     0.10f, 300,
                     TRACK_CONTINUOUS_STOP_AREA + 0.01f, 300, 0),
                 "raw close observation must brake before filter catches up");
    ok &= expect(!continuous_distance_allowed(
                     TRACK_CONTINUOUS_STOP_AREA, 300, 0.10f, 300),
                 "crossing the close boundary must arm pulse-only approach");

    RobotState close_robot;
    close_robot.pulse_approach_latched = true;
    close_robot.reset_ball_target();
    ok &= expect(!close_robot.pulse_approach_latched,
                 "pulse-only latch must reset only with the target identity");
    ok &= expect(PULSE_APPROACH_SPEED < TRACK_CONTINUOUS_MAX_SPEED &&
                     PULSE_APPROACH_US <= FORWARD_PULSE_US,
                 "latched close approach must be slower and no longer than far drive");

    ok &= expect(grab_distance_ready(
                     GRAB_AREA, GRAB_BOTTOM_Y,
                     GRAB_AREA * 0.90f, GRAB_BOTTOM_Y - 10),
                 "small raw-box jitter must not indefinitely block a stable grab");
    ok &= expect(!grab_distance_ready(
                     GRAB_AREA, GRAB_BOTTOM_Y,
                     GRAB_AREA * 0.80f, GRAB_BOTTOM_Y - 10),
                 "a materially farther raw observation must block a stale filtered grab");

    const ContinuousTrackCommand far =
        track_command(TRACK_CONTINUOUS_SLOW_AREA,
                      TRACK_CONTINUOUS_SLOW_BOTTOM_Y, 0);
    const ContinuousTrackCommand near =
        track_command(TRACK_CONTINUOUS_STOP_AREA * 0.95f,
                      TRACK_CONTINUOUS_STOP_BOTTOM_Y - 5, 0);
    ok &= expect(far.left > near.left &&
                     near.left >= TRACK_CONTINUOUS_MIN_SPEED,
                 "continuous approach must slow down near the pulse boundary");
    const float quarter_area = TRACK_CONTINUOUS_SLOW_AREA +
        (TRACK_CONTINUOUS_STOP_AREA - TRACK_CONTINUOUS_SLOW_AREA) * 0.25f;
    const ContinuousTrackCommand early_slow = track_command(
        quarter_area, TRACK_CONTINUOUS_SLOW_BOTTOM_Y, 0);
    ok &= expect(early_slow.slowdown_progress > 0.25f,
                 "nonlinear curve must decelerate harder than a linear ramp");
    const ContinuousTrackCommand bottom_close = track_command(
        TRACK_CONTINUOUS_SLOW_AREA,
        TRACK_CONTINUOUS_STOP_BOTTOM_Y - 10, 0);
    ok &= expect(bottom_close.left < far.left,
                 "bbox bottom must independently trigger early slowdown");

    if (!ok) return 1;
    std::puts("hybrid_tracking_test: PASS");
    return 0;
}
