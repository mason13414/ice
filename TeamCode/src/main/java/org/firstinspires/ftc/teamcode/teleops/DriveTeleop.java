package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Drive-only teleop, for when the rest of the robot is not wired or does not exist yet.
 * <p>
 * It builds only the follower, so there is no intake, feed, flywheel or turret to fail
 * init. If this OpMode starts but the full teleop does not, the missing piece is one of
 * those four hardware names rather than the drive or the Pinpoint.
 * <p>
 * Controls:
 * <ul>
 *   <li>Left stick: drive and strafe</li>
 *   <li>Right stick: turn</li>
 * </ul>
 * The stick signs match MainTeleop, so a wheel that is backwards here is backwards there.
 */
@TeleOp(name = "Drive Only", group = "Teleop")
public class DriveTeleop extends OpMode {

    private Follower follower;

    @Override
    public void init() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addData("OpMode", "Drive only — no intake, feed, flywheel or turret");
        telemetry.addData("Controls", "left stick drive, right stick turn");
        telemetry.update();
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        follower.manual(forward, lateral, turn);
        follower.update();

        Pose pose = follower.pose();
        telemetry.addData("input", "fwd %.2f  lat %.2f  turn %.2f", forward, lateral, turn);
        telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
    }
}
