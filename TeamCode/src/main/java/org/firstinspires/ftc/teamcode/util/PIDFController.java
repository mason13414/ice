package org.firstinspires.ftc.teamcode.util;

/**
 * A small PID controller, written for the turret.
 * <p>
 * Deliberately plain: proportional, integral and derivative on the error, with the
 * integral term clamped so it cannot wind up while the motor is pushing against a stop,
 * and the output clamped so a caller can never ask for more power than it allowed.
 * <p>
 * The gains are in the caller's units. For the turret that means error in degrees and
 * output in motor power (-1 to 1), so kP = 0.02 turns a 10 degree error into 0.2 power.
 * <p>
 * The derivative is taken from the error itself, low-passed, because the turret's encoder
 * is coarser than the loop rate (about 1.2 degrees per count) and a raw derivative would
 * be mostly noise.
 */
public class PIDFController {

    /** How much of the previous derivative estimate is kept each loop. */
    private static final double DERIVATIVE_SMOOTHING = 0.7;

    /** Used when the loop time cannot be measured yet. 50 Hz, the Control Hub's nomimal rate. */
    private static final double NOMINAL_DT = 0.02;

    private double kP;
    private double kI;
    private double kD;

    /** Limit on the integral term itself, in output units. */
    private double integralTermRange = 1.0;
    /** Limit on the returned output, in output units. */
    private double outputRange = 1.0;

    private double integral;
    private double lastError;
    private double lastDerivative;
    private long lastTimeNanos = 0;

    public PIDFController(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void setPID(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    /** Caps the integral term, in output units. Keeps windup bounded. */
    public void setIntegralTermRange(double range) {
        integralTermRange = Math.abs(range);
    }

    /** Caps the returned output, in output units. */
    public void setOutputRange(double range) {
        outputRange = Math.abs(range);
    }

    /** Call when the setpoint jumps or the controller is idle, so old error is forgotten. */
    public void reset() {
        integral = 0;
        lastError = 0;
        lastDerivative = 0;
        lastTimeNanos = 0;
    }

    /**
     * @return the output for this loop, clamped to +-outputRange.
     */
    public double calculate(double measured, double setpoint) {
        double dt = timeStep();
        double error = setpoint - measured;

        if (kI != 0) {
            integral += error * dt;
        } else {
            integral = 0;
        }
        double integralTerm = clamp(kI * integral, -integralTermRange, integralTermRange);

        double derivative = (error - lastError) / dt;
        derivative = DERIVATIVE_SMOOTHING * lastDerivative
                + (1.0 - DERIVATIVE_SMOOTHING) * derivative;

        lastError = error;
        lastDerivative = derivative;

        double output = kP * error + integralTerm + kD * derivative;
        return clamp(output, -outputRange, outputRange);
    }

    /** Seconds since the last call, guarded against pauses in the loop. */
    private double timeStep() {
        long now = System.nanoTime();
        if (lastTimeNanos == 0) {
            lastTimeNanos = now;
            return NOMINAL_DT;
        }
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;
        // A stalled loop or a resumed OpMode gives a nonsense dt; fall back to nominal.
        if (dt <= 0 || dt > 0.1) {
            return NOMINAL_DT;
        }
        return dt;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
