package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Robot-specific numbers that are NOT part of Pedro Pathing.
 * <p>
 * Every value here is a clean default for the brand-new BioBuzz robot. None of last
 * season's tuned numbers were copied over, because the robot, motors and mechanisms
 * are all different. Anything that must be measured on the real robot is marked TODO.
 */
public class Constants {

    public static class Drivetrain {
        /**
         * Four 6000 RPM bare motors, 9T -> 108T (12:1), 104 mm wheels.
         * 500 RPM output * (pi * 104 mm) = about 107 in/s of free speed.
         * This is only documentation: Pedro 3 measures the real value during AutoTune.
         */
        public static final double OUTPUT_RPM = 500.0;
        public static final double GEAR_RATIO = 108.0 / 9.0;
        public static final double WHEEL_DIAMETER_MM = 104.0;
        public static final double FREE_SPEED_IN_PER_SEC = 107.0; // TODO: confirm with AutoTune

        /** Driver slow mode. 1.0 is full speed. */
        public static final double NOT_TURBO_POWER = 0.6;
        public static final double TURBO_POWER = 1.0;
    }

    public static class Intake {
        /** 1.0 runs the intake in, negative spits out. TODO: tune on the robot. */
        public static final double INTAKE_POWER = 1.0;
        public static final double SPIT_POWER = -0.7;
    }

    public static class Feed {
        /** Pushes the game element into the flywheel. TODO: tune on the robot. */
        public static final double FEED_POWER = 1.0;
        public static final double SPIT_POWER = -1.0;
    }

    public static class Shooter {
        /** goBILDA 5203 encoder: 28 counts per revolution of the motor shaft. */
        public static final double ENCODER_CPR = 28.0;
        /** Flywheel motor gearbox: motor revolutions per output revolution. TODO: confirm cartridge. */
        public static final double GEAR_RATIO = 1.0;
        /** Counts per flywheel revolution, which is what the RPM numbers are measured against. */
        public static final double TICKS_PER_REV = ENCODER_CPR * GEAR_RATIO;

        /**
         * The flywheel motor's built-in velocity PIDF, applied at startup. All zero until the
         * Flywheel Tuner finds real numbers: with F = 0 the motor applies no feedforward, so
         * the wheel will NOT spin until these are filled in.
         * TODO: tune with the Flywheel Tuner OpMode, then copy its numbers here.
         */
        public static final double PIDF_P = 0.0;
        public static final double PIDF_I = 0.0;
        public static final double PIDF_D = 0.0;
        public static final double PIDF_F = 0.0;

        /** Flywheel speed while shooting. TODO: build the distance -> RPM table on the robot. */
        public static final double NEAR_RPM = 0.0;
        public static final double FAR_RPM = 0.0;

        /**
         * Placeholder flywheel speed used while NEAR_RPM / FAR_RPM are still 0, so the
         * shoot toggle actually spins the wheel. This is NOT a measured value: it is a
         * deliberately slow, safe speed. TODO: replace by filling in the shot table.
         */
        public static final double DEFAULT_RPM = 1600.0;

        /** How close the flywheel must be to its target before we trust a shot. */
        public static final double RPM_TOLERANCE = 75.0;
    }

    public static class Turret {
        /** The turret motor: a 435 RPM goBILDA, so 435 motor-output RPM at full power. */
        public static final double MOTOR_OUTPUT_RPM = 435.0;
        /** goBILDA encoder: 28 counts per revolution of the motor shaft (before the gearbox). */
        public static final double TICKS_PER_REV = 28.0;
        /**
         * Internal gearbox of a 435 RPM goBILDA motor: 5.2 motor revolutions per output
         * revolution. The encoder sits on the motor shaft, so its counts pass through this
         * as well as the turret's own reduction.
         * TODO: if the encoder turns out to be on the output shaft, set this to 1.0.
         */
        public static final double MOTOR_GEARBOX_RATIO = 5.2;
        /** 2 motor-output revolutions per turret revolution: the turret's 2:1 reduction. */
        public static final double GEAR_RATIO = 2.0;
        /**
         * Counts per full turret revolution: 28 * 5.2 * 2 = about 291.
         * Verify once: turn the turret exactly one turn by hand and expect ~291 ticks.
         */
        public static final double TICKS_PER_TURRET_REV = TICKS_PER_REV * MOTOR_GEARBOX_RATIO * GEAR_RATIO;
        /** One encoder count is 360 / 291 = about 1.24 degrees of turret rotation. */
        public static final double DEGREES_PER_TICK = 360.0 / TICKS_PER_TURRET_REV;
        /** Fastest the turret can physically turn: 435 RPM / 2 * 6 = about 1305 degrees/s. */
        public static final double MAX_TURRET_DEG_PER_SEC = MOTOR_OUTPUT_RPM / GEAR_RATIO * 6.0;

        // Gains for the turret's PID, in degrees (error) -> power (output).
        // Tune in this order on the real robot, recompiling after each step:
        //   KP until it reaches the target without much overshoot,
        //   KD if it still oscillates,
        //   KS rises from 0 until it no longer stops short of the target,
        //   KV last, while driving, until the turret keeps up without lagging,
        //   KI only if a steady offset is left over. It is off by default because
        //   integral on a geared turret usually shows up as slow oscillation.
        /** Proportional gain. TODO: tune on the robot, then copy it back here. */
        public static final double KP = 0.0;
        /** Integral gain. Leave 0 until KP, KD and KS are settled. TODO: tune. */
        public static final double KI = 0.0;
        /** Derivative gain. TODO: tune on the robot. */
        public static final double KD = 0.0;
        /** Constant push that breaks static friction. TODO: tune on the robot. */
        public static final double KS = 0.0;
        /** Power per degree/second the aimed angle is moving (the "lead" while driving). TODO: tune. */
        public static final double KV = 0.0;
        /** Cap on the integral term itself, in power units, so windup cannot add up. TODO: tune. */
        public static final double I_TERM_MAX = 0.2;

        public static final double MAX_POWER = 0.5;

        /**
         * Largest rate the commanded angle can appear to move, used when converting the
         * target into the kV feedforward. Keeps a wrap through +-180 from looking like a
         * 10,000 deg/s command.
         */
        public static final double MAX_RATE_DEG_PER_SEC = 540.0;
        /** Time constant of the low-pass on that rate, in seconds. Bigger = smoother, laggier. */
        public static final double RATE_FILTER_TAU_SEC = 0.1;
        /** Below this rate, and inside the tolerance, the motor is left to the brake. */
        public static final double IDLE_RATE_DEG_PER_SEC = 10.0;
        /**
         * Stop correcting inside this many degrees. One encoder count is 1.24 degrees, so
         * this is deliberately loose while the gains are still 0. TODO: tighten to about
         * 2 degrees once KP, KD and KS are tuned, to stop the turret wandering mid-shot.
         */
        public static final double TOLERANCE_DEG = 7.0;

        /** Software limit so a mis-aimed target cannot wrap the turret. TODO: measure limits. */
        public static final double MIN_ANGLE_DEG = -180.0;
        public static final double MAX_ANGLE_DEG = 180.0;
    }

    public static class Field {
        /**
         * The two places the turret aims at, in Pedro field coordinates (inches, the same
         * frame Robot.getPose() reports in). Both sit at x = 57, one on each side of the
         * field's mid-line in y: the robot shoots at the goal on the side it is on, which is
         * what Turret.selectGoal decides from the current y.
         * <p>
         * These are the RED goals. TODO: the blue-side pair has not been provided yet, so
         * blue matches would aim at red's goal positions; supply the blue pair before then.
         */
        public static final Pose GOAL_A = new Pose(57.0, 90.0, 0.0);
        public static final Pose GOAL_B = new Pose(57.0, 51.0, 0.0);
        /** Aiming runs only when this is true; it is true now that both goals are real. */
        public static final boolean GOALS_CONFIGURED = true;

        /**
         * Field y at which the aim target swaps between the two goals, in inches. It is the
         * midpoint between the two goals' y (51 and 90, so 70.5), which is where the robot is
         * equally close to both: above this line the turret shoots at GOAL_A (y = 90), below
         * it at GOAL_B (y = 51).
         */
        public static final double GOAL_SWITCH_Y = 70.0;

        /**
         * How far past the switch line the robot has to go before the aim target changes,
         * in inches. The turret only swaps goals when y clears GOAL_SWITCH_Y by this much,
         * so sitting exactly on the line (or a pose estimate jittering there) cannot make it
         * flip between the two goals and swing back and forth. Adjust as needed; 0 turns the
         * dead band off, and something like 2-3 inches is typical.
         */
        public static final double GOAL_SWITCH_DEADBAND = 2.0;
    }

    public static class Vision {
        /**
         * Extra offset applied to the AprilTag pose if the camera is not where last
         * season's camera was. TODO: measure on the new robot.
         */
        public static final Pose TAG_POSE_OFFSET = new Pose(0, 0);
        /** How many camera frames to average when re-localizing. */
        public static final int RELOCALIZE_SAMPLES = 10;
    }
}
