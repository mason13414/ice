package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Finds the flywheel motor's built-in velocity PIDF without recompiling.
 * <p>
 * This tunes the SDK's velocity loop, not our own code: the coefficients go straight to
 * the motor with setPIDFCoefficients, which is what Shooter uses to hold a speed. Start
 * with F, because with F = 0 the loop has no feedforward and the wheel will not spin no
 * matter how high P is; F is roughly 32767 divided by the motor's top speed in ticks per
 * second, so a wheel that free-runs at 6000 RPM (2800 ticks/s on a 28-count encoder) wants
 * something near 11.7. Raise F until the measured RPM lands near the target at full
 * throttle, then use P to close whatever is left.
 * <p>
 * When it behaves, copy P and F into Constants.Shooter.PIDF_P / PIDF_F.
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends OpMode {

    private static final double[] STEP_SIZES = {10.0, 1.0, 0.1, 0.01, 0.001};
    /**
     * Target speeds to flip between with Y, in RPM. The wide 4000 <-> 1500 gap is there
     * to watch the wheel accelerate and coast down: hold one, then tap Y and watch how
     * long Measured RPM takes to cross the gap.
     */
    private static final double HIGH_RPM = 4000;
    private static final double LOW_RPM = 1500;

    private Shooter shooter;

    private double p = Constants.Shooter.PIDF_P;
    private double f = Constants.Shooter.PIDF_F;
    private boolean highTarget = true;
    private int stepIndex = 1;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Flywheel Tuner");
        telemetry.addLine("Y: swap target RPM (4000 <-> 1500)   B: step size");
        telemetry.addLine("D-pad left/right: tune F (feedforward, raise this first)");
        telemetry.addLine("D-pad up/down: tune P   A: reset P and F to 0");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            highTarget = !highTarget;
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }
        if (gamepad1.dpadRightWasPressed()) {
            f += STEP_SIZES[stepIndex];
        }
        if (gamepad1.dpadLeftWasPressed()) {
            f -= STEP_SIZES[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            p += STEP_SIZES[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            p -= STEP_SIZES[stepIndex];
        }
        if (gamepad1.aWasPressed()) {
            p = 0;
            f = 0;
        }

        double targetRpm = highTarget ? HIGH_RPM : LOW_RPM;

        shooter.setPidf(p, 0, 0, f);
        shooter.setTargetRpm(targetRpm);

        telemetry.addData("Target RPM", "%.0f", targetRpm);
        telemetry.addData("Measured RPM", "%.0f", shooter.getRpm());
        telemetry.addData("Error RPM", "%.0f", targetRpm - shooter.getRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.addLine("----------------------------");
        telemetry.addData("Tuning P (D-pad up/down)", "%.4f", p);
        telemetry.addData("Tuning F (D-pad left/right)", "%.4f", f);
        telemetry.addData("Step size (B)", "%.4f", STEP_SIZES[stepIndex]);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}
