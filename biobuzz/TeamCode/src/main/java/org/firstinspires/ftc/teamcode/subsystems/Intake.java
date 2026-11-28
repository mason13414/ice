package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * The intake: one motor, no sensors.
 * <p>
 * BRAKE is deliberate — it stops the rolls free-spinning a game element back out when
 * the intake switches off.
 */
public class Intake {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "intake";

    /** TODO: confirm on the robot. Flip to REVERSE if it spits instead of pulling in. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    private final DcMotor motor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    /** Pulls game elements in. */
    public void run() {
        motor.setPower(Constants.Intake.INTAKE_POWER);
    }

    /** Runs the rolls backwards to clear a jam. */
    public void spit() {
        motor.setPower(Constants.Intake.SPIT_POWER);
    }

    public void stop() {
        motor.setPower(0);
    }
}
