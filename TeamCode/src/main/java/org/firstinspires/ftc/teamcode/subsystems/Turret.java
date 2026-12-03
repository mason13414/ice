package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.util.PIDFController;

/**
 * The turret: one 435 RPM goBILDA motor with its own encoder and a 2:1 reduction to the
 * turret, so about 291 encoder counts per turn of the turret and 1.24 degrees per count.
 * <p>
 * There is no absolute sensor, so the angle only means anything after {@link #zero()} has
 * been called with the turret resting against a known position. Zeroing sets that position
 * to 0 degrees and everything afterwards is relative to it, clamped to
 * {@link Constants.Turret#MIN_ANGLE_DEG} / {@link Constants.Turret#MAX_ANGLE_DEG} so the
 * software cannot drive the turret into its hard stops.
 * <p>
 * Tracking lives in this class, not in Robot: {@link #update(Pose)} takes the robot's pose,
 * decides which goal is being shot at (the target swaps as the robot crosses
 * {@link Constants.Field#GOAL_SWITCH_Y}, with a dead band so it cannot flicker on the line),
 * aims at it and then drives the motor there.
 * <p>
 * Control is a PID on angle plus two feedforward terms:
 * <ul>
 *   <li>kS x sign(error): constant push to break the gearbox's static friction, which a
 *       P-only loop on this turret leaves a few degrees short of the target.</li>
 *   <li>kV x (rate the commanded angle is moving): the "lead". While the robot drives or
 *       turns, the angle the turret must hold keeps changing; this term supplies the power
 *       to follow that sweep instead of waiting for an error to build up first.</li>
 * </ul>
 * All five gains are settable at runtime so the Turret Tuner OpMode can find them without
 * recompiling; they start at whatever Constants.Turret says (all zero until tuned).
 */
public class Turret {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "turret";

    /** TODO: confirm on the robot. Flip to REVERSE if a positive target turns it the wrong way. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    private final DcMotor motor;
    private final PIDFController controller;

    /** Loop clock, used to turn a changing target into a rate for the kV term. */
    private final ElapsedTime clock = new ElapsedTime();

    // Gains, copied from Constants at construction and changeable at runtime by the tuner.
    private double kS = Constants.Turret.KS;
    private double kV = Constants.Turret.KV;

    /** Ticks read when the turret was last zeroed, so angle is relative to that. */
    private double zeroOffsetTicks = 0;

    private double targetDeg = 0;
    /** Degrees per second the commanded angle is currently moving; drives the kV term. */
    private double targetRateDegPerSec = 0;
    private double lastTargetDeg = 0;
    private double lastUpdateSec = 0;
    private boolean firstUpdate = true;

    /** False after {@link #stop()}, so a stopped turret stays stopped until asked again. */
    private boolean enabled = true;

    private double lastPower = 0;

    /** Which half of the field the robot was last seen on; decides which goal is active. */
    private boolean highSide = true;
    private boolean sideInitialized = false;
    private Pose activeGoal = Constants.Field.GOAL_A;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        // Encoder is still readable in this mode; it just does not run a built-in loop.
        // Position control is done below, in driveToTarget().
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE holds the turret where it is between corrections instead of letting the
        // gearbox coast past the target.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);

        controller = new PIDFController(Constants.Turret.KP, Constants.Turret.KI, Constants.Turret.KD);
        controller.setIntegralTermRange(Constants.Turret.I_TERM_MAX);
        controller.setOutputRange(1.0);
    }

    /** Call with the turret resting against its hard stop: that position becomes 0 degrees. */
    public void zero() {
        zeroOffsetTicks = motor.getCurrentPosition();
        targetDeg = 0;
        targetRateDegPerSec = 0;
        lastTargetDeg = 0;
        // Zeroing usually happens at the start of a match, so re-decide which side of the
        // field we are on the next time a pose arrives instead of trusting last match's.
        sideInitialized = false;
        controller.reset();
        applyPower(0);
    }

    /** Lets update() drive the motor again after a {@link #stop()}. */
    public void enable() {
        enabled = true;
    }

    /** Sets the PID gains at runtime; the Turret Tuner calls this every loop. */
    public void setGains(double kP, double kI, double kD) {
        controller.setPID(kP, kI, kD);
    }

    /** Sets the breakaway (kS) and lead (kV) feedforward gains at runtime. */
    public void setFeedforward(double kS, double kV) {
        this.kS = kS;
        this.kV = kV;
    }

    /** Encoder counts since the last zero, measured at the motor shaft. */
    public double getTicks() {
        return motor.getCurrentPosition() - zeroOffsetTicks;
    }

    /** Turret angle in degrees, relative to where it was zeroed. */
    public double getAngleDeg() {
        return getTicks() * Constants.Turret.DEGREES_PER_TICK;
    }

    /** Sets the angle to hold, in degrees, clamped to the turret's limits. */
    public void setTargetDeg(double deg) {
        targetDeg = clamp(deg, Constants.Turret.MIN_ANGLE_DEG, Constants.Turret.MAX_ANGLE_DEG);
        enabled = true;
    }

    /** Moves the target by a relative amount; used by the teleop tuning buttons. */
    public void nudgeTargetDeg(double deltaDeg) {
        setTargetDeg(targetDeg + deltaDeg);
    }

    public double getTargetDeg() {
        return targetDeg;
    }

    public double getErrorDeg() {
        return clamp(targetDeg, Constants.Turret.MIN_ANGLE_DEG, Constants.Turret.MAX_ANGLE_DEG) - getAngleDeg();
    }

    /** Degrees per second the commanded angle is moving; for telemetry while tuning. */
    public double getTargetRateDegPerSec() {
        return targetRateDegPerSec;
    }

    /** Last power sent to the motor; for telemetry while tuning. */
    public double getPower() {
        return lastPower;
    }

    /** True when the turret is within its tolerance of the target angle. */
    public boolean atTarget() {
        return Math.abs(getErrorDeg()) <= Constants.Turret.TOLERANCE_DEG;
    }

    /** The goal currently being shot at; Robot uses it for the distance table too. */
    public Pose getActiveGoal() {
        return activeGoal;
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

    /**
     * Run once per loop with the robot's current pose. The turret picks the goal for this
     * position, aims at it, then drives to the angle it computed.
     */
    public void update(Pose robotPose) {
        selectGoal(robotPose);
        if (Constants.Field.GOALS_CONFIGURED) {
            aimAt(robotPose, activeGoal);
        }
        driveToTarget();
    }

    /** Drives to whatever target is already set, without tracking. Used by the turret tuner. */
    public void update() {
        driveToTarget();
    }

    /**
     * Chooses which goal to shoot at from the robot's y, with a dead band around the switch
     * line: crossing needs to clear the line by GOAL_SWITCH_DEADBAND inches before the
     * target changes, so a robot sitting on the line cannot flicker between the two goals
     * and swing the turret back and forth.
     * <p>
     * Above the switch line it aims at GOAL_A, below it GOAL_B. Swap the two below if the
     * halves come out backwards.
     */
    private void selectGoal(Pose robotPose) {
        double y = robotPose.y();
        double switchY = Constants.Field.GOAL_SWITCH_Y;
        double band = Constants.Field.GOAL_SWITCH_DEADBAND;

        if (!sideInitialized) {
            // First pose after a zero: no history, so take the side we are on right now.
            highSide = y > switchY;
            sideInitialized = true;
        } else if (y > switchY + band) {
            highSide = true;
        } else if (y < switchY - band) {
            highSide = false;
        } // else: inside the dead band, keep the side we already had

        activeGoal = highSide ? Constants.Field.GOAL_A : Constants.Field.GOAL_B;
    }

    private void driveToTarget() {
        double now = clock.seconds();
        double dt = firstUpdate ? 0.02 : Math.max(1e-3, now - lastUpdateSec);
        firstUpdate = false;
        lastUpdateSec = now;

        if (!enabled) {
            applyPower(0);
            lastTargetDeg = targetDeg;
            return;
        }

        // How fast the commanded angle is moving. A jump caused by wrapping through +-180
        // (or by auto-aim switching goals) would look like a huge rate, so clamp it, then
        // low-pass it so a single noisy loop cannot kick the motor.
        double rawRate = (targetDeg - lastTargetDeg) / dt;
        lastTargetDeg = targetDeg;
        rawRate = clamp(rawRate,
                -Constants.Turret.MAX_RATE_DEG_PER_SEC, Constants.Turret.MAX_RATE_DEG_PER_SEC);
        double alpha = clamp(dt / (Constants.Turret.RATE_FILTER_TAU_SEC + dt), 0, 1);
        targetRateDegPerSec += alpha * (rawRate - targetRateDegPerSec);

        double target = clamp(targetDeg, Constants.Turret.MIN_ANGLE_DEG, Constants.Turret.MAX_ANGLE_DEG);
        double current = getAngleDeg();
        double error = target - current;

        // Close enough and not tracking a moving target: hold with the brake, keep quiet.
        if (Math.abs(error) <= Constants.Turret.TOLERANCE_DEG
                && Math.abs(targetRateDegPerSec) < Constants.Turret.IDLE_RATE_DEG_PER_SEC) {
            controller.reset();
            applyPower(0);
            return;
        }

        double power = controller.calculate(current, target);
        power += Math.signum(error) * kS;
        power += kV * targetRateDegPerSec;
        applyPower(clamp(power, -Constants.Turret.MAX_POWER, Constants.Turret.MAX_POWER));
    }

    /** Cuts power and stays cut until {@link #setTargetDeg(double)} or {@link #enable()}. */
    public void stop() {
        enabled = false;
        targetRateDegPerSec = 0;
        controller.reset();
        applyPower(0);
    }

    private void applyPower(double power) {
        if (power != lastPower) {
            motor.setPower(power);
            lastPower = power;
        }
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
