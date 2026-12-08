package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

/**
 * Blue auto that tips the hive twice.

 * Sequence:
 *   1. Shoot preload from the start spot at the top (shoot spot A, upper hive).
 *   2. Drive along the top wall into the garden while intaking, collect the 4 pollen.
 *   3. Drive to the opposite (bottom) side and shoot into the lower hive (shoot spot B).
 *   4. Drive to the flower (between blue loading zone and red garden), intake.
 *   5. Drive back to the bottom shoot spot B and shoot.
 *   6. Park in the blue loading zone.

 * Poses are Pedro coordinates (inches, origin bottom-left of the field, 144x144),
 * measured from area.jpeg (pose = robot center). The start pose is taken from PreshootBlue.
 * Assumes the intake and shooter are on the robot as noted per pose. Approximate: verify in
 * the Pedro visualizer / on the field. The auto does not aim, so each shoot pose's HEADING
 * must point at its hive.
 */
@Autonomous(name = "Blue2Tip", group = "Autonomous")
public class Blue2Tip extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------------------------------------------------------------- poses
    // Blue hives (center structure): lower ~(84.5, 56), upper ~(84.5, 83), x spans ~73-96.5.
    // The structure spans x ~46-97, y ~47-98.

    // Shoot spot A = start (from PreshootBlue): top of the field, facing -y at the upper hive.
    private final Pose startPose       = poseFactory.of(144 - 54.5, 144 - 7.5, -90);
    private final Pose shootPoseA      = startPose;

    // Garden (top-right, balls along the top wall at x ~133-143, y ~142). Drive +x along the wall.
    private final Pose gardenStartPose = poseFactory.of(121, 133, 0);    // front just before first pollen
    private final Pose gardenEndPose   = poseFactory.of(132, 133, 0);    // front touching right wall, row swept

    // Garden end -> shoot B: down the east side of the field, around the center structure.
    // Keeps the robot's half-size (10-11 in) plus a 6 in turning allowance from the structure
    // (edge 96.5 + 11 + 6 = x 114).
    private final Pose gardenToBVia1   = poseFactory.of(114, 118, 0);    // above the structure (y 98-)
    private final Pose gardenToBVia2   = poseFactory.of(114, 36, 90);    // below the lower hive (y 47+)

    // Shoot spot B: bottom of the field, facing +y at the lower hive. Used for both bottom shots.
    private final Pose shootPoseB      = poseFactory.of(84, 11, 90);

    // Bottom flower on the wall at ~(95, 3); it can only be reached from its front (+y side).
    // Approach pose is straight in front of it (clear of the flower and the lower hive at
    // y 47+). Same heading as flowerPose, so the last move is a straight line in along -y
    // and the exit is the same line back out.
    private final Pose flowerApproachPose = poseFactory.of(95, 28, 90);
    private final Pose flowerPose      = poseFactory.of(95, 12, 90);   // touching the flower

    // Blue loading zone x 132-144, y 25-47.5. Robot (20 deep) can't fully fit in the 12 in
    // depth: center is 11 in from the right wall so it overlaps the zone - check the rules.
    private final Pose loadingZonePose = poseFactory.of(133, 36, 90);

    // Shoot B -> loading zone: east along the bottom, clear of the bottom flower.
    private final Pose toLoadingVia    = poseFactory.of(114, 36, 90);

    // ---------------------------------------------------------------- shooter settings
    private static final double VELOCITY_A = 2450;   // TODO tune for shoot spot A
    private static final double VELOCITY_B = 2450;   // TODO tune for shoot spot B
    private static final double VELOCITY_TOLERANCE = 200;

    private static final double FEED_TIME = 3.0;
    private static final double SPINUP_TIMEOUT = 5.0;
    private static final double DRIVE_TIMEOUT = 8.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double FLOWER_INTAKE_TIME = 3.0;   // seconds to intake at the flower

    // ---------------------------------------------------------------- hardware
    private final VelocityMotor flywheel = new VelocityMotor(
            RobotConstants.tunedController,
            RobotConstants.dataFilterValue
    );
    private final Blocker blocker = new Blocker();
    private final Intake intake = new Intake();
    private final FlowerIntake flower = new FlowerIntake();

    private final ElapsedTime timer = new ElapsedTime();
    private String step = "INIT";

    // ---------------------------------------------------------------- main sequence
    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        flywheel.init(
                hardwareMap,
                RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection
        );
        blocker.init(hardwareMap);
        intake.init(hardwareMap);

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

            // 2. garden: along the top wall, intake while sweeping the 4 pollen
            step = "GARDEN";
            drive(line(shootPoseA, gardenStartPose));
            intakeOn();
            drive(line(gardenStartPose, gardenEndPose));
            intakeOff();

            // 3. opposite (bottom) side, shoot into the lower hive
            step = "SHOOT B";
            driveThrough(gardenEndPose, gardenToBVia1, gardenToBVia2, shootPoseB);
            shoot(VELOCITY_B);

            // 4. flower: intake
            step = "FLOWER";
            drive(line(shootPoseB, flowerApproachPose));
            intakeOn();
            drive(line(flowerApproachPose, flowerPose));
            flower.setPosition(RobotConstants.Flower_DOWN);//flower servo needs to be put
            // straight in, constant heading
            hold(FLOWER_INTAKE_TIME);                      // sit at the flower, intake running
            intakeOff();
            flower.setPosition(RobotConstants.Flower_UP);

            // 5. back to the bottom shoot spot, shoot
            step = "SHOOT B AGAIN";
            driveThrough(flowerPose, flowerApproachPose, shootPoseB);   // straight back out first
            shoot(VELOCITY_B);

            // 6. park in blue loading zone
            step = "PARK";
            driveThrough(shootPoseB, toLoadingVia, loadingZonePose);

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

    /** Follow a path and block until it finishes (or times out). */
    private void drive(Path path) {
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

    /** Drive straight lines through each consecutive pair of poses, stopping at each waypoint. */
    private void driveThrough(Pose... route) {
        for (int i = 0; i < route.length - 1 && opModeIsActive(); i++) {
            drive(line(route[i], route[i + 1]));
        }
    }

    /** Straight line, heading interpolated from -> to. */
    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private void savePoseToBlackboard() {
        Pose pose = follower.pose();

        blackboard.put("x", pose.x());
        blackboard.put("y", pose.y());
        blackboard.put("heading", Math.toDegrees(pose.heading()));
        blackboard.put("yawPos", 0.0);
    }
}
