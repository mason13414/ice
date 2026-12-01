package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.ShooterConstants;

/**
 * The shooter: one goBILDA flywheel motor, no hood.
 * <p>
 * The FTC SDK's built-in velocity loop (RUN_USING_ENCODER + setVelocity) holds wheel
 * speed, which is why there is no PID code here — last season's hand-written PIDF is
 * gone along with the library it sat on.
 * <p>
 * Speed is the only thing that changes with distance, so it comes from the measured
 * Desmos fit in {@link ShooterConstants#flywheelSpeed(double)}. The two-point
 * NEAR_RPM / FAR_RPM interpolation that used to live in Robot is gone.
 */
public class Shooter {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "flywheel1";

    /**
     * REVERSE: this season's shooter is an undershooter, so the wheel launches the element
     * from underneath and spins the opposite way to an over-the-top shooter. Flip back to
     * FORWARD if a jog test shows it spinning the wrong way.
     */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;

    private final DcMotorEx flywheel;
    private double targetRpm = 0;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        flywheel.setDirection(DIRECTION);
        // No holding torque wanted: a flywheel should coast down, not brake.
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // The SDK's own velocity loop uses these. They start at Constants.Shooter.PIDF_*,
        // which are zero until the Flywheel Tuner finds real numbers.
        applyPidf(Constants.Shooter.PIDF_P, Constants.Shooter.PIDF_I,
                Constants.Shooter.PIDF_D, Constants.Shooter.PIDF_F);
        flywheel.setPower(0);
    }

    /**
     * Sets the motor's built-in velocity PIDF at runtime; the Flywheel Tuner calls this.
     * The coefficients are the SDK's, in ticks per second, not our RPM. With F = 0 the loop
     * has no feedforward, so the wheel will not spin however large P is set.
     */
    public void setPidf(double p, double i, double d, double f) {
        applyPidf(p, i, d, f);
    }

    private void applyPidf(double p, double i, double d, double f) {
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f));
    }

    /**
     * @param rpm flywheel speed in RPM; 0 stops the wheel.
     *            TODO: tune the SDK velocity PIDF once the real wheel is spinning.
     */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
        if (targetRpm == 0) {
            flywheel.setPower(0);
            return;
        }
        flywheel.setVelocity(rpmToTicksPerSecond(targetRpm));
    }

    /** Immediately cuts power. The wheel coasts down because the motor is in FLOAT. */
    public void stop() {
        targetRpm = 0;
        flywheel.setPower(0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /**
     * Measured wheel speed, converted from the motor's encoder. Reported as a magnitude:
     * the motor is mounted REVERSE for the undershooter, and the wheel only ever spins
     * one way, so a signed encoder read is never useful here.
     */
    public double getRpm() {
        return Math.abs(flywheel.getVelocity()) * 60.0 / Constants.Shooter.TICKS_PER_REV;
    }

    /** True when the wheel is spinning at (or very near) the requested speed. */
    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) <= Constants.Shooter.RPM_TOLERANCE;
    }

    public boolean isSpinning() {
        return targetRpm > 0;
    }

    private static double rpmToTicksPerSecond(double rpm) {
        return rpm * Constants.Shooter.TICKS_PER_REV / 60.0;
    }
}
