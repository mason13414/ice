package org.firstinspires.ftc.teamcode;

/**
 * Shot math for the shooter, from the Desmos fits measured on the robot.
 * <p>
 * The robot has no hood this time around, so only {@link #flywheelSpeed(double)} is wired
 * up: it takes the distance to the goal in inches (the same field distance that
 * {@code Robot.distanceToGoal()} reports) and returns the flywheel RPM.
 * <p>
 * {@link #hoodAngle(double)} and {@link #launchTime(double)} are kept, unused, for when a
 * hood goes back on the robot or shot timing is wanted.
 * <p>
 * The flywheel offset is runtime calibration: it starts at zero and is added to the
 * model's output, so a field adjustment does not mean re-fitting the curve and recompiling.
 */
public class ShooterConstants {

    /** Hard travel limits, so a bad fit or a big offset cannot command past the hardware. */
    private static final double MIN_RPM = 800.0;
    private static final double MAX_RPM = 2600.0;
    private static final double MIN_HOOD = 0.11;
    private static final double MAX_HOOD = 0.904;

    // =========================================================
    // TUNING OFFSETS (runtime calibration)
    // =========================================================
    private static double flywheelOffset = 0;
    private static double hoodOffset = 0;

    // =========================================================
    // FLYWHEEL MODEL (Desmos exponential fit)
    // x = distance
    // =========================================================
    public static double flywheelSpeed(double x) {

        double base = -0.0000071478 * Math.pow(x, 4)
                + 0.00210417 * Math.pow(x, 3)
                - 0.143982 * Math.pow(x, 2)
                + 7.47151 * x
                + 790.27778;

        double rpm = base + flywheelOffset;

        // safety clamp (prevent runaway RPM)
        return clamp(rpm, MIN_RPM, MAX_RPM);
    }

    // =========================================================
    // HOOD MODEL (Desmos quartic fit) — UNUSED: this robot has no hood
    // x = distance
    // =========================================================
    public static double hoodAngle(double x) {

        double base = (-2.67701e-9 * Math.pow(x, 4))
                + (1.17287e-6 * Math.pow(x, 3))
                - (0.000160011 * Math.pow(x, 2))
                + (0.00522588 * x)
                + 0.702778;

        double pos = base + hoodOffset;

        // servo safety limits
        return clamp(pos, MIN_HOOD, MAX_HOOD);
    }

    // =========================================================
    // OPTIONAL: SHOT TIMING MODEL (if you use it later)
    // =========================================================
    public static double launchTime(double x) {
        return 0.000018211 * Math.pow(x, 2)
                - 0.00173368 * x
                + 0.713636;
    }

    // =========================================================
    // TUNING METHODS
    // =========================================================
    public static void addFlywheelOffset(double f) {
        flywheelOffset += f;
    }

    /** No hood on the robot right now, so this only affects {@link #hoodAngle(double)}. */
    public static void addHoodOffset(double h) {
        hoodOffset += h;
    }

    public static double getFlywheelOffset() {
        return flywheelOffset;
    }

    public static double getHoodOffset() {
        return hoodOffset;
    }

    // =========================================================
    // UTILITY
    // =========================================================
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
