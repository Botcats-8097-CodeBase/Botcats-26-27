package org.firstinspires.ftc.teamcode.autos.archived;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
// import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

/**
 * Blue auto that tips the hive twice.

 * Sequence:
 *   1. Shoot preload from the start spot at the top (shoot spot A, upper hive).
 *   2. Sweep along the top wall through the Garden with the intake running.
 *   3. Drive to the opposite (bottom) side and shoot into the lower hive (shoot spot B).
 *   4. Line up with the flower, drive in and intake, then back out.
 *   5. Drive back to the bottom shoot spot B and shoot.
 *   6. Park in the blue loading zone.

 * Poses are Pedro coordinates (inches, origin bottom-left of the field, 144x144),
 * measured from area.jpeg (pose = robot center). The start pose is taken from PreshootBlue.
 * Assumes the intake and shooter are on the robot as noted per pose. Approximate: verify in
 * the Pedro visualizer / on the field. The auto does not aim, so each shoot pose's HEADING
 * must point at its hive.
 */
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@Autonomous(name = "Blue2Tip", group = "Autonomous")
public class Blue2Tip extends LinearOpMode {

    private Follower follower;

    // ---------------------------------------------------------------- shooter settings
    private static final double VELOCITY_A = 2450;   // TODO tune for shoot spot A
    private static final double VELOCITY_B = 2450;   // TODO tune for shoot spot B
    private static final double VELOCITY_TOLERANCE = 200;

    private static final double FEED_TIME = 3.0;
    private static final double SPINUP_TIMEOUT = 5.0;
    private static final double DRIVE_TIMEOUT = 5.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double FLOWER_INTAKE_TIME = 2.0;

    // ---------------------------------------------------------------- hardware
    private final VelocityMotor flywheel = new VelocityMotor(
            RobotConstants.tunedController,
            RobotConstants.dataFilterValue
    );
    private final Blocker blocker = new Blocker();
    private final Intake intake = new Intake();
    // private final FlowerIntake flower = new FlowerIntake();

    private final ElapsedTime timer = new ElapsedTime();
    private String step = "INIT";

    // ---------------------------------------------------------------- main sequence
    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(AutoPoses.BLUE_SHOT_A);

        flywheel.init(
                hardwareMap,
                RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection
        );
        blocker.init(hardwareMap);
        intake.init(hardwareMap);

        // Flower servo setup is disabled for this auto.
        // flower.init(hardwareMap);
        // flower.setPosition(RobotConstants.FLOWER_UP);

        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intake.setIntakeMotor(0);
        flywheel.stop();

        telemetry.addLine("Tip Hive Blue Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        try {
            // 1. preload into the upper hive from the start spot
            step = "SHOOT PRELOAD";
            shoot(VELOCITY_A);

            // 2. Sweep along the top wall with the intake running.
            step = "GARDEN";
            drive(line(AutoPoses.BLUE_SHOT_A, AutoPoses.BLUE_GARDEN_START));
            intakeOn();
            drive(line(AutoPoses.BLUE_GARDEN_START, AutoPoses.BLUE_GARDEN_END)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.30)));
            intakeOff();

            // 3. opposite (bottom) side, shoot into the lower hive
            step = "SHOOT B";
            driveThrough(AutoPoses.BLUE_GARDEN_END, AutoPoses.BLUE_GARDEN_TO_B_VIA_1, AutoPoses.BLUE_GARDEN_TO_B_VIA_2, AutoPoses.BLUE_GARDEN_TO_B_VIA_3, AutoPoses.BLUE_SHOT_B);
            shoot(VELOCITY_B);

            // 4. Line up before driving under the Flower.
            step = "FLOWER APPROACH";
            driveThrough(AutoPoses.BLUE_SHOT_B, AutoPoses.BLUE_BOTTOM_FLOWER_TURN, AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH);
            // flower.setPosition(RobotConstants.FLOWER_DOWN);
            drive(line(AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH, AutoPoses.BLUE_BOTTOM_FLOWER_PICKUP));

            step = "FLOWER INTAKE";
            intakeOn();
            hold(FLOWER_INTAKE_TIME);
            intakeOff();

            // Back out of the Flower.
            step = "FLOWER RETREAT";
            drive(line(AutoPoses.BLUE_BOTTOM_FLOWER_PICKUP, AutoPoses.BLUE_BOTTOM_FLOWER_RETREAT));
            // flower.setPosition(RobotConstants.FLOWER_UP);

            // 5. Back up to the approach pose before turning toward shot B.
            step = "SHOOT B AGAIN";
            drive(line(AutoPoses.BLUE_BOTTOM_FLOWER_RETREAT, AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH));
            drive(flowerReturnTurn());
            drive(line(AutoPoses.BLUE_BOTTOM_FLOWER_TURN, AutoPoses.BLUE_SHOT_B));
            shoot(VELOCITY_B);

            // 6. park in blue loading zone
            step = "PARK";
            driveThrough(AutoPoses.BLUE_SHOT_B, AutoPoses.BLUE_LOADING_VIA, AutoPoses.BLUE_LOADING_ZONE);

            step = "DONE";
        } finally {
            stopShooter();
            savePoseToBlackboard();
        }
    }

    // ---------------------------------------------------------------- actions
    private void intakeOn() {
        intake.setIntakeMotor(INTAKE_POWER);
    }

    private void intakeOff() {
        intake.setIntakeMotor(0);
    }

    /** Follow a path and block until it finishes or times out. */
    private void drive(Path path) {
        if (!opModeIsActive()) return;
        follower.follow(path);
        timer.reset();
        do {
            tick();
        } while (opModeIsActive() && follower.isBusy() && timer.seconds() < DRIVE_TIMEOUT);
    }

    /** Spin up to velocity, wait for speed, feed for FEED_TIME, then stop the shooter. Robot stays still. */
    private void shoot(double velocity) {
        flywheel.setTargetVelocity(velocity);
        timer.reset();
        while (opModeIsActive() && !atTargetVelocity()) {
            if (timer.seconds() >= SPINUP_TIMEOUT) {
                stopShooter();   // never reached speed - skip shot, keep the balls
                return;
            }
            tick();
        }

        blocker.setPosition(RobotConstants.BLOCKER_OPEN);
        intakeOn();

        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_TIME) {
            tick();
        }

        stopShooter();
    }

    // ---------------------------------------------------------------- helpers
    /** One loop iteration: keeps follower, flywheel PIDF and telemetry alive. */
    private void tick() {
        follower.update();
        flywheel.update();
        savePoseToBlackboard();

        telemetry.addData("Step", step);
        telemetry.addData("Target Velocity", flywheel.getTargetVelocity());
        telemetry.addData("Current Velocity", flywheel.getCurrVel());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();

        idle();
    }

    private boolean atTargetVelocity() {
        return flywheel.getTargetVelocity() > 0
                && Math.abs(flywheel.getCurrVel() - flywheel.getTargetVelocity()) <= VELOCITY_TOLERANCE;
    }

    private void stopShooter() {
        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intake.setIntakeMotor(0);
        flywheel.stop();
    }

    /** Stay put for the given time while keeping the follower, flywheel and telemetry updating. */
    private void hold(double seconds) {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < seconds) {
            tick();
        }
    }

    /** Follow each straight segment separately, stopping at each waypoint. */
    private void driveThrough(Pose... route) {
        for (int i = 0; i < route.length - 1 && opModeIsActive(); i++) {
            drive(line(route[i], route[i + 1]));
        }
    }

    /** Straight line, heading interpolated from -> to. */
    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private Path flowerReturnTurn() {
        double startHeading = AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH.heading();
        double headingChange = AutoPoses.BLUE_BOTTOM_FLOWER_TURN.heading() - startHeading;

        // Ease into and out of the half-turn while staying clear of the bottom wall.
        return Paths.line(AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH, AutoPoses.BLUE_BOTTOM_FLOWER_TURN)
                .heading((curve, progress) -> {
                    double eased = progress * progress * (3 - 2 * progress);
                    return startHeading + headingChange * eased;
                })
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35));
    }

    private void savePoseToBlackboard() {
        Pose pose = follower.pose();

        blackboard.put("isRed", false);
        blackboard.put("x", pose.x());
        blackboard.put("y", pose.y());
        blackboard.put("heading", Math.toDegrees(pose.heading()));
        blackboard.put("yawPos", 0.0);
    }
}
