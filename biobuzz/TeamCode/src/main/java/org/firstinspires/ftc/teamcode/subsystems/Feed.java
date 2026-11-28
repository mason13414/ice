package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * The transfer: the motor that pushes a game element from the intake into the flywheel.
 * <p>
 * It is a motor this year, not a servo, so there is no position to hold — it either
 * spins at a fixed power or it does not. Nothing reads its encoder; feeding is timed by
 * whoever calls {@link #run()}.
 */
public class Feed {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "transfer";

    /** TODO: confirm on the robot. Flip to REVERSE if it pushes away from the flywheel. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    private final DcMotor motor;

    public Feed(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE keeps the element from rolling back into the intake between shots.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    /** Pushes a game element toward the flywheel. */
    public void run() {
        motor.setPower(Constants.Feed.FEED_POWER);
    }

    /** Runs backwards to clear a jam. */
    public void spit() {
        motor.setPower(Constants.Feed.SPIT_POWER);
    }

    public void stop() {
        motor.setPower(0);
    }
}
