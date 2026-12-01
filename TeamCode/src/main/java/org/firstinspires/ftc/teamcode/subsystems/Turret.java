package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Drives the robot with Pedro and tracks the turret at a field goal.
 * <p>
 * One OpMode, no Robot: gamepad1 drives, gamepad2 works the turret. The aim is the angle
 * from the robot's pose to the goal, minus the robot's heading, wrapped to +-180 degrees
 * and clamped to the turret's travel, then a plain PID on the tick error drives the motor
 * there. Which goal is aimed at follows {@link Constants.Field} with its dead band, so the
 * aim never flickers between the two goals on the switch line.
 */
@TeleOp(name = "Turret")
public class Turret extends OpMode {

    // ==============================
    // PEDRO
    // ==============================
    private Follower follower;

    // ==============================
    // TURRET
    // ==============================
    private DcMotorEx turretMotor;

    public static double TURRET_P = 0.005;
    public static double TURRET_I = 0.0;
    public static double TURRET_D = 0.0002;

    // TODO: this robot's ~291 counts per turret turn. Turn the turret once by hand and
    // expect about that many ticks; change it here if a commanded angle comes out ~2x off.
    public static double TICKS_PER_ROTATION = Constants.Turret.TICKS_PER_TURRET_REV;
    public static double TURRET_ZERO = 0.0;
    public static double TURRET_LIMIT = 175.0;

    private double turretIntegral = 0;
    private double turretLastError = 0;
    private double turretOffsetDeg = 0;

    private final ElapsedTime turretPIDTimer = new ElapsedTime();

    private boolean xPressed = false;
    private boolean leftPressed = false;
    private boolean rightPressed = false;

    /** Which goal is being aimed at, decided by the robot's y with a dead band. */
    private Pose activeGoal = Constants.Field.GOAL_A;
    private boolean highSide = true;
    private boolean sideInitialized = false;

    // ==============================
    // INIT
    // ==============================
    @Override
    public void init() {

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);

        follower.setPose(new Pose(137, 8, Math.toRadians(90)));

        follower.update();

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turretMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        turretPIDTimer.reset();
    }

    // ==============================
    // LOOP
    // ==============================
    @Override
    public void loop() {

        follower.update();

        Pose robotPose = follower.pose();

        // ==============================
        // DRIVE
        // ==============================
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.65
        );

        // ==============================
        // TURRET OFFSET
        // ==============================
        if (gamepad2.dpad_left && !leftPressed) {
            turretOffsetDeg += 2;
            leftPressed = true;
        }

        if (!gamepad2.dpad_left) {
            leftPressed = false;
        }

        if (gamepad2.dpad_right && !rightPressed) {
            turretOffsetDeg -= 2;
            rightPressed = true;
        }

        if (!gamepad2.dpad_right) {
            rightPressed = false;
        }

        // ==============================
        // RESET TURRET ENCODER
        // ==============================
        if (gamepad2.x && !xPressed) {

            turretMotor.setMode(
                    DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );

            turretMotor.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );

            turretIntegral = 0;
            turretLastError = 0;

            turretPIDTimer.reset();

            xPressed = true;
        }

        if (!gamepad2.x) {
            xPressed = false;
        }

        // ==============================
        // PICK THE GOAL
        // ==============================
        selectGoal(robotPose);

        // ==============================
        // TURRET TRACKING
        // ==============================
        double deltaX = activeGoal.x() - robotPose.x();
        double deltaY = activeGoal.y() - robotPose.y();

        double angleToGoal = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        double robotHeadingDeg = Math.toDegrees(
                robotPose.heading()
        );

        double headingError = angleToGoal - robotHeadingDeg;

        while (headingError > 180) headingError -= 360;
        while (headingError < -180) headingError += 360;

        if (headingError > 170) headingError -= 180;
        else if (headingError < -170) headingError += 180;

        headingError = Math.max(
                -TURRET_LIMIT,
                Math.min(TURRET_LIMIT, headingError)
        );

        double turretDeg =
                TURRET_ZERO + headingError + turretOffsetDeg;

        double targetTicks =
                (turretDeg / 360.0) * TICKS_PER_ROTATION;

        double currentTicks = turretMotor.getCurrentPosition();

        double error = targetTicks - currentTicks;

        double dt = turretPIDTimer.seconds();
        turretPIDTimer.reset();

        if (dt <= 0) dt = 0.001;
        if (dt > 0.05) dt = 0.05;

        turretIntegral += error * dt;

        double derivative =
                (error - turretLastError) / dt;

        double output =
                (TURRET_P * error)
                        + (TURRET_I * turretIntegral)
                        + (TURRET_D * derivative);

        output = Math.max(-1.0, Math.min(1.0, output));

        turretMotor.setPower(output);

        turretLastError = error;

        // ==============================
        // TELEMETRY
        // ==============================
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", robotHeadingDeg);
        telemetry.addData("Goal", "x %.0f  y %.0f", activeGoal.x(), activeGoal.y());
        telemetry.addData("Angle To Goal", angleToGoal);
        telemetry.addData("Turret Target", turretDeg);
        telemetry.addData("Turret Offset", turretOffsetDeg);
        telemetry.addData("Turret Error", error);
        telemetry.addData("Turret Power", output);

        telemetry.update();
    }

    /**
     * Chooses which goal to aim at from the robot's y, with the same dead band the turret
     * tracking used: crossing the switch line has to clear it by
     * {@link Constants.Field#GOAL_SWITCH_DEADBAND} inches before the aim changes, so a robot
     * sitting on the line cannot flicker between the two goals and swing the turret.
     */
    private void selectGoal(Pose robotPose) {
        double y = robotPose.y();
        double switchY = Constants.Field.GOAL_SWITCH_Y;
        double band = Constants.Field.GOAL_SWITCH_DEADBAND;

        if (!sideInitialized) {
            highSide = y > switchY;
            sideInitialized = true;
        } else if (y > switchY + band) {
            highSide = true;
        } else if (y < switchY - band) {
            highSide = false;
        }

        activeGoal = highSide ? Constants.Field.GOAL_A : Constants.Field.GOAL_B;
    }

    @Override
    public void stop() {
        turretMotor.setPower(0);
    }
}
