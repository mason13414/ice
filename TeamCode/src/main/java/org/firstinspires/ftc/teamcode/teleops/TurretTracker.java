package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Turret tracking, lifted out of last season's michianaBlue OpMode into a public class the
 * teleops hold instead of copying the math into their loop.
 * <p>
 * Each loop it turns the robot pose into an angle to the goal, wraps that error to
 * +-180 degrees, clamps it to the turret's travel, converts it to encoder ticks and runs a
 * plain PID on the tick error, exactly as michianaBlue did. The goal itself comes from
 * {@link Constants.Field} with the same side swap and dead band the turret subsystem used,
 * so the shooter's distance and the turret's aim still agree.
 * <p>
 * The gains, tick count, zero, limit and trim are public fields: they are this class's
 * version of the {@code @Configurable} statics, changeable from a tuner or telemetry
 * without recompiling the loop.
 */
public class TurretTracker {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "turret";

    /**
     * michianaBlue tuned P = 0.005 and D = 0.0002 on a turret with 1130.882 ticks per turn.
     * This turret is about 291 ticks per turn ({@link Constants.Turret#TICKS_PER_TURRET_REV}),
     * so the same power per degree needs them scaled up by 1130.882 / 291.2, which gives the
     * defaults below. TODO: retune on the robot; I is still off.
     */
    public double p = 0.0194;
    public double i = 0.0;
    public double d = 0.00078;

    /** Encoder counts per full turret revolution. */
    public double ticksPerRotation = Constants.Turret.TICKS_PER_TURRET_REV;
    /** Angle of the turret when its encoder reads zero, in degrees. */
    public double zeroDeg = 0.0;
    /** Largest aim error the turret is allowed to chase, in degrees. */
    public double limitDeg = 175.0;
    /** Driver trim added to every aim, in degrees. */
    public double offsetDeg = 0.0;

    /** Loop time is capped so one slow loop cannot slam the derivative and integral. */
    private static final double MAX_DT_SEC = 0.05;
    private static final double MIN_DT_SEC = 1e-3;

    private final DcMotorEx motor;
    private final ElapsedTime pidTimer = new ElapsedTime();

    private double integral = 0;
    private double lastErrorTicks = 0;
    private double errorTicks = 0;
    private double targetDeg = 0;
    private double lastPower = 0;

    /** The field goal currently being aimed at; Robot uses it for the shot distance. */
    private Pose goal = Constants.Field.GOAL_A;
    private boolean highSide = true;
    private boolean sideInitialized = false;

    public TurretTracker(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        // TODO: flip to REVERSE if a positive target turns the turret the wrong way.
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // RUN_USING_ENCODER + setPower, the same pairing michianaBlue used: the SDK's own
        // velocity loop turns our PID output into motor speed, which is snappier than raw
        // power and still comes to a stop when the PID settles at 0.
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // BRAKE holds the turret where it is between corrections.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        pidTimer.reset();
    }

    /**
     * Call with the turret resting against its known position: that spot becomes 0 degrees
     * and the PID starts clean. Also the "zero" button's action in teleop.
     */
    public void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        integral = 0;
        lastErrorTicks = 0;
        errorTicks = 0;
        targetDeg = 0;
        lastPower = 0;
        pidTimer.reset();
        // Zeroing usually happens at the start of a match, so re-decide which side of the
        // field we are on the next time a pose arrives.
        sideInitialized = false;
        motor.setPower(0);
    }

    /** Moves the driver trim by a relative amount, in degrees. */
    public void nudgeOffsetDeg(double deltaDeg) {
        offsetDeg += deltaDeg;
    }

    /** Aims at the goal for this pose and drives the turret there. Call once per loop. */
    public void update(Pose robotPose) {
        selectGoal(robotPose);

        double deltaX = goal.x() - robotPose.x();
        double deltaY = goal.y() - robotPose.y();

        double angleToGoal = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double robotHeadingDeg = Math.toDegrees(robotPose.heading());

        double headingError = angleToGoal - robotHeadingDeg;

        while (headingError > 180) headingError -= 360;
        while (headingError < -180) headingError += 360;

        // Ported as-is from michianaBlue: past 170 degrees the old code flips the aim by
        // 180 instead of letting the turret run into its limit, which parks it near
        // straight ahead when the goal is behind the robot.
        if (headingError > 170) {
            headingError -= 180;
        } else if (headingError < -170) {
            headingError += 180;
        }

        headingError = clamp(headingError, -limitDeg, limitDeg);

        targetDeg = zeroDeg + headingError + offsetDeg;

        double targetTicks = (targetDeg / 360.0) * ticksPerRotation;
        double currentTicks = motor.getCurrentPosition();

        errorTicks = targetTicks - currentTicks;

        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt > MAX_DT_SEC) dt = MAX_DT_SEC;
        if (dt < MIN_DT_SEC) dt = MIN_DT_SEC;

        integral += errorTicks * dt;

        double derivative = (errorTicks - lastErrorTicks) / dt;

        double output = (p * errorTicks) + (i * integral) + (d * derivative);
        output = clamp(output, -1.0, 1.0);

        motor.setPower(output);
        lastErrorTicks = errorTicks;
        lastPower = output;
    }

    /**
     * Picks the goal from the robot's y, with the same dead band as the turret subsystem:
     * crossing the line has to clear it by {@link Constants.Field#GOAL_SWITCH_DEADBAND}
     * inches before the aim changes, so a pose jittering on the line cannot swing the
     * turret back and forth.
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

        goal = highSide ? Constants.Field.GOAL_A : Constants.Field.GOAL_B;
    }

    /** The goal currently being aimed at. */
    public Pose getGoal() {
        return goal;
    }

    /** Angle the turret is trying to hold, in degrees. */
    public double getTargetDeg() {
        return targetDeg;
    }

    /** Turret angle in degrees, relative to the last encoder reset. */
    public double getAngleDeg() {
        return motor.getCurrentPosition() * 360.0 / ticksPerRotation;
    }

    /** Remaining aim error in degrees. */
    public double getErrorDeg() {
        return errorTicks * 360.0 / ticksPerRotation;
    }

    /** Last power sent to the turret motor. */
    public double getPower() {
        return lastPower;
    }

    /** Driver trim currently applied, in degrees. */
    public double getOffsetDeg() {
        return offsetDeg;
    }

    /** True when the turret is within its tolerance of the target angle. */
    public boolean atTarget() {
        return Math.abs(getErrorDeg()) <= Constants.Turret.TOLERANCE_DEG;
    }

    /** Cuts power and clears the PID state. */
    public void stop() {
        integral = 0;
        lastPower = 0;
        motor.setPower(0);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
