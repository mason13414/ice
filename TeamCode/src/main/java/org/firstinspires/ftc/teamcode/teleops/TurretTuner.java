package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Finds the turret's gains without recompiling.
 * <p>
 * It drives the turret directly — no Pedro, no pose, no auto-aim — so it works with nothing
 * but the turret motor plugged in. Point the turret at a known angle, press X to call that
 * 0 degrees, then walk the target with the D-pad and turn gains up until it tracks.
 * <p>
 * Order that works: kS first (it is what unsticks the gearbox; with every gain at 0 the
 * turret will not move at all), then kP for speed, kD if it overshoots or buzzes, then kV
 * if it lags while the target is sweeping. kI last and only if a steady offset is left.
 * <p>
 * When it behaves, copy the five numbers into Constants.Turret and delete nothing else.
 */
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends OpMode {

    private static final String[] GAIN_NAMES = {"kP", "kI", "kD", "kS", "kV"};
    private static final double[] STEP_SIZES = {1.0, 0.1, 0.01, 0.001, 0.0001};
    /** How far one D-pad press moves the target angle. */
    private static final double TARGET_STEP_DEG = 5.0;

    private Turret turret;

    /** Live gains: 0..2 are the PID, 3 is kS and 4 is kV. */
    private final double[] gains = {
            Constants.Turret.KP,
            Constants.Turret.KI,
            Constants.Turret.KD,
            Constants.Turret.KS,
            Constants.Turret.KV
    };

    private int gainIndex = 0;
    private int stepIndex = 1;
    private double targetDeg = 0;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        turret.zero();
        targetDeg = 0;
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret Tuner");
        telemetry.addLine("A: pick a gain   B: step size");
        telemetry.addLine("D-pad up/down: change the gain");
        telemetry.addLine("D-pad left/right: move the target");
        telemetry.addLine("X: zero here   Y: reset all gains to 0");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Pick which gain is being edited.
        if (gamepad1.aWasPressed()) {
            gainIndex = (gainIndex + 1) % gains.length;
        }
        // Pick how big a step each press makes.
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }

        // Change the selected gain. Up increases, down decreases.
        if (gamepad1.dpadUpWasPressed()) {
            gains[gainIndex] += STEP_SIZES[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            gains[gainIndex] -= STEP_SIZES[stepIndex];
        }

        // Move the angle the turret is chasing, so you can watch it settle from different errors.
        if (gamepad1.dpadLeftWasPressed()) {
            targetDeg -= TARGET_STEP_DEG;
        }
        if (gamepad1.dpadRightWasPressed()) {
            targetDeg += TARGET_STEP_DEG;
        }

        // Whatever the turret is pointing at right now becomes 0 degrees.
        if (gamepad1.xWasPressed()) {
            turret.zero();
            targetDeg = 0;
        }

        // Back to nothing so you can start a clean sweep.
        if (gamepad1.yWasPressed()) {
            for (int i = 0; i < gains.length; i++) {
                gains[i] = 0;
            }
        }

        turret.setGains(gains[0], gains[1], gains[2]);
        turret.setFeedforward(gains[3], gains[4]);
        turret.setTargetDeg(targetDeg);
        turret.update();

        telemetry.addData("Target", "%.1f deg", turret.getTargetDeg());
        telemetry.addData("Angle", "%.1f deg", turret.getAngleDeg());
        telemetry.addData("Error", "%.1f deg", turret.getErrorDeg());
        telemetry.addData("Power", "%.3f", turret.getPower());
        telemetry.addData("Rate", "%.0f deg/s", turret.getTargetRateDegPerSec());
        telemetry.addData("At target", turret.atTarget());
        telemetry.addLine("----------------------------");
        for (int i = 0; i < gains.length; i++) {
            telemetry.addData(GAIN_NAMES[i] + (i == gainIndex ? "  <-- editing" : ""),
                    "%.4f", gains[i]);
        }
        telemetry.addData("Step size (B)", "%.4f", STEP_SIZES[stepIndex]);
        telemetry.addData("Limits", "%.0f to %.0f deg",
                Constants.Turret.MIN_ANGLE_DEG, Constants.Turret.MAX_ANGLE_DEG);
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }
}
