package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * The turret: one goBILDA motor with its own encoder.
 * <p>
 * Last season the turret was two CR servos and the angle came from the transfer motor's
 * encoder as a hack. This year the angle is read from the turret motor itself, so the
 * only numbers that matter are the encoder's 28 counts per motor revolution and the
 * 2:1 reduction to the turret — 56 counts, about 6.4 degrees per count.
 * <p>
 * Because there is no absolute sensor, the turret's angle is only meaningful after
 * {@link #zero()} has been called with the turret against its hard stop.
 */
public class Turret {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "turret1";

    /** TODO: confirm on the robot. Flip to REVERSE if a positive target turns it the wrong way. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    private final DcMotor motor;

    /** Ticks read when the turret was last zeroed, so angle is relative to that. */
    private double offsetTicks = 0;
    private double targetDeg = 0;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        // The encoder is still readable in this mode; it just is not used for a built-in
        // velocity loop. Position control is done below, in update().
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    /** Call with the turret resting against its hard stop: that position becomes 0 degrees. */
    public void zero() {
        offsetTicks = motor.getCurrentPosition();
        targetDeg = 0;
        motor.setPower(0);
    }

    /** Encoder counts since the last zero, measured at the motor shaft. */
    public double getTicks() {
        return motor.getCurrentPosition() - offsetTicks;
    }

    /** Turret angle in degrees, relative to where it was zeroed. */
    public double getAngleDeg() {
        return getTicks() * Constants.Turret.DEGREES_PER_TICK;
    }

    public void setTargetDeg(double deg) {
        targetDeg = clamp(deg, Constants.Turret.MIN_ANGLE_DEG, Constants.Turret.MAX_ANGLE_DEG);
    }

    public double getTargetDeg() {
        return targetDeg;
    }

    /** Run once per loop, after the pose is up to date. */
    public void update() {
        double error = targetDeg - getAngleDeg();

        if (Math.abs(error) < Constants.Turret.TOLERANCE_DEG) {
            motor.setPower(0);
            return;
        }

        // P plus a constant breakaway term: friction on the turret is large enough that a
        // pure P loop stalls a few degrees short of the target.
        double power = Constants.Turret.KP * error + Math.signum(error) * Constants.Turret.KS;
        motor.setPower(clamp(power, -Constants.Turret.MAX_POWER, Constants.Turret.MAX_POWER));
    }

    public boolean atTarget() {
        return Math.abs(targetDeg - getAngleDeg()) <= Constants.Turret.TOLERANCE_DEG;
    }

    /**
     * Aims at a field position. The turret angle is relative to the robot, so the robot's
     * heading is subtracted from the field angle to the target, then wrapped to +-180.
     */
    public void aimAt(Pose robotPose, Pose targetPose) {
        double dx = targetPose.x() - robotPose.x();
        double dy = targetPose.y() - robotPose.y();
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = Math.toDegrees(robotPose.heading());
        setTargetDeg(wrapDegrees(fieldAngleDeg - robotHeadingDeg));
    }

    public void stop() {
        motor.setPower(0);
    }

    private static double wrapDegrees(double deg) {
        double wrapped = (deg + 180.0) % 360.0;
        if (wrapped < 0) {
            wrapped += 360.0;
        }
        return wrapped - 180.0;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
