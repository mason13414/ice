package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * The shooter: one goBILDA flywheel motor, no second wheel, no hood.
 * <p>
 * With no hood the only control is wheel speed, so the FTC SDK's own velocity loop
 * (RUN_USING_ENCODER + setVelocity) does the work and there is no PID code here.
 * Speed is the only thing that changes with distance, so the shot table lives in
 * {@link Constants.Shooter#NEAR_RPM} / {@link Constants.Shooter#FAR_RPM}.
 */
public class Shooter {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "flywheel1";

    /** TODO: confirm on the robot. Flip to FORWARD if the wheel spins the wrong way. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;

    private final DcMotorEx flywheel;

    /** Requested speed in RPM; 0 means the wheel is off. */
    private double targetRpm = 0;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        flywheel.setDirection(DIRECTION);
        // FLOAT, not BRAKE: a flywheel should coast down. Braking a spinning wheel is
        // hard on the motor and on the mount.
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stop();
    }

    /**
     * @param rpm flywheel speed in RPM; 0 stops the wheel.
     *            TODO: tune the SDK velocity PIDF once the real wheel is spinning.
     */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
        if (targetRpm == 0) {
            // Turn off with setPower, not setVelocity(0): a velocity target of zero
            // would make the velocity loop hold the wheel still instead of coasting.
            flywheel.setPower(0);
            return;
        }
        flywheel.setVelocity(targetRpm * Constants.Shooter.TICKS_PER_REV / 60.0);
    }

    /** Cuts power immediately; the wheel coasts down because the motor is in FLOAT. */
    public void stop() {
        targetRpm = 0;
        flywheel.setPower(0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Measured wheel speed, converted from the motor's encoder. */
    public double getRpm() {
        return flywheel.getVelocity() * 60.0 / Constants.Shooter.TICKS_PER_REV;
    }

    /** True when the wheel is spinning at (or very near) the requested speed. */
    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) <= Constants.Shooter.RPM_TOLERANCE;
    }
}
