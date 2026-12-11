package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.utils.Limelight;
import org.firstinspires.ftc.teamcode.utils.LimelightAim;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

/**
 * Blue auto that tips the hive twice.

 * Sequence:
 *   1. Shoot preload from the start spot at the top (shoot spot A, upper hive).
 *   2. Drive along the top wall into the garden while intaking, collect the 4 pollen.
 *   3. Return to shot A and check for its Hive tag. Use shot B if the tag is missing.
 *   4. Line up with the flower, lower the servo, drive in and intake, then back out before raising it.
 *   5. Drive back to the bottom shoot spot B and shoot.
 *   6. Park in the blue loading zone.

 * Poses are Pedro coordinates (inches, origin bottom-left of the field, 144x144),
 * measured from area.jpeg (pose = robot center). The start pose is taken from PreshootBlue.
 * Assumes the intake and shooter are on the robot as noted per pose. Approximate: verify in
 * the Pedro visualizer / on the field. Each shoot pose's heading points at its Hive cell.
 */
@Autonomous(name = "Blue2TipLimelight", group = "Autonomous")
public class Blue2TipLimelight extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------------------------------------------------------------- poses
    // Blue hives (center structure): lower ~(84.5, 56), upper ~(84.5, 83), x spans ~73-96.5.
    // The structure spans x ~46-97, y ~47-98.

    // Shoot spot A = start (from PreshootBlue): top of the field, facing -y at the upper hive.
    private final Pose startPose       = poseFactory.of(144 - 54.5, 144 - 7.5, -90);
    private final Pose shootPoseA      = startPose;

    // Garden (top-right, balls along the top wall at x ~133-143, y ~142). Drive +x along the wall.
    private final Pose gardenStartPose = poseFactory.of(105, 135, 20);    // front just before first pollen
    private final Pose gardenEndPose   = poseFactory.of(132, 135, 20);    // front touching right wall, row swept

    // Leave the Garden wall before turning back toward the upper Hive cell.
//    private final Pose gardenExitPose = poseFactory.of(114, 118, 0);
    private final Pose shotAApproachPose = poseFactory.of(89.5, 130, -90);

    // Shoot spot B: bottom of the field, facing +y at the lower hive. Used for both bottom shots.
    private final Pose shootPoseB      = poseFactory.of(84, 14, 90);

    // Move away from the wall before turning to face the Flower.
    private final Pose flowerTurnPose = poseFactory.of(84, 28, 90);
    private final Pose flowerApproachPose = poseFactory.of(95, 28, -90);
    private final Pose hiveCrossingPose = poseFactory.of(72, 28, -90);

    // Stay lined up with the Flower while pulling in and backing out 6 inches.
    private final Pose flowerPose = poseFactory.of(95, 18, -90);
    private final Pose flowerRetreatPose = poseFactory.of(95, 24, -90);

    // Blue loading zone x 132-144, y 25-47.5. Robot (20 deep) can't fully fit in the 12 in
    // depth: center is 11 in from the right wall so it overlaps the zone - check the rules.
    private final Pose loadingZonePose = poseFactory.of(133, 36, 90);

    // Shoot B -> loading zone: east along the bottom, clear of the bottom flower.
    private final Pose toLoadingVia    = poseFactory.of(114, 36, 90);

    // ---------------------------------------------------------------- shooter settings
    private static final double VELOCITY_A = 2450;   // TODO tune for shoot spot A
    private static final double VELOCITY_B = 2450;   // TODO tune for shoot spot B
    private static final double VELOCITY_TOLERANCE = 200;
    private static final int SHOT_A_TAG_ID = 43;
    private static final int SHOT_B_TAG_ID = 40;
    private static final double TAG_CHECK_TIME = 0.5;
    private static final double AIM_TOLERANCE_DEGREES = 1.5;

    private static final double FEED_TIME = 3.0;
    private static final double SPINUP_TIMEOUT = 5.0;
    private static final double DRIVE_TIMEOUT = 8.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double FLOWER_INTAKE_TIME = 2.0;

    // ---------------------------------------------------------------- hardware
    private final VelocityMotor flywheel = new VelocityMotor(
            RobotConstants.tunedController,
            RobotConstants.dataFilterValue
    );
    private final Blocker blocker = new Blocker();
    private final Intake intake = new Intake();
//    private final FlowerIntake flower = new FlowerIntake();
    private final Limelight limelight = new Limelight();
    private final LimelightAim limelightAim = new LimelightAim();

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
        limelight.init(hardwareMap);

        // Map the Flower intake servo before the FLOWER step commands it.
//        flower.init(hardwareMap);
//        flower.setPosition(RobotConstants.Flower_UP);

        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intake.setIntakeMotor(0);
        flywheel.stop();

        telemetry.addLine("Tip Hive Blue Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        try {
            // 1. preload into the upper hive from the start spot
            step = "SHOOT PRELOAD";
            shoot(VELOCITY_A, SHOT_A_TAG_ID);

            // 2. garden: along the top wall, intake while sweeping the 4 pollen
            step = "GARDEN";
            drive(line(shootPoseA, gardenStartPose));
            intakeOn();
            drive(line(gardenStartPose, gardenEndPose));
            intakeOff();

            // 3. Return to shot A and look for the blue Hive tag for this side.
            step = "CHECK SHOT A TAG";
            driveThrough(gardenEndPose, shotAApproachPose, shootPoseA);
            boolean tagVisible = waitForShotATag();
            if (isStopRequested()) return;
            if (tagVisible) {
                step = "SHOOT GARDEN POLLEN AT A";
                shoot(VELOCITY_A, SHOT_A_TAG_ID);
            }

            step = "CROSS TO B SIDE";
            drive(line(follower.pose(), hiveCrossingPose));
            if (tagVisible) {
                step = "FLOWER LINEUP";
                drive(line(hiveCrossingPose, flowerApproachPose));
            } else {
                step = "SHOOT GARDEN POLLEN AT B";
                drive(line(hiveCrossingPose, shootPoseB));
                shoot(VELOCITY_B, SHOT_B_TAG_ID);

                step = "FLOWER LINEUP";
                driveThrough(follower.pose(), flowerTurnPose, flowerApproachPose);
            }

            // 4. Both routes are lined up for the straight drive under the Flower.
            step = "FLOWER APPROACH";
//            flower.setPosition(RobotConstants.Flower_DOWN);
            drive(line(flowerApproachPose, flowerPose));

            step = "FLOWER INTAKE";
            intakeOn();
            hold(FLOWER_INTAKE_TIME);
            intakeOff();

            // Back out with the servo down, then raise it once clear of the Flower.
            step = "FLOWER RETREAT";
            drive(line(flowerPose, flowerRetreatPose));
//            flower.setPosition(RobotConstants.Flower_UP);

            // 5. Back up to the approach pose before turning toward shot B.
            step = "SHOOT B AGAIN";
            driveThrough(flowerRetreatPose, flowerApproachPose, flowerTurnPose, shootPoseB);
            shoot(VELOCITY_B, SHOT_B_TAG_ID);

            // 6. park in blue loading zone
            step = "PARK";
            driveThrough(shootPoseB, toLoadingVia, loadingZonePose);

            step = "DONE";
        } finally {
            stopShooter();
            limelight.stop();
            savePoseToBlackboard();
        }
    }

    // ---------------------------------------------------------------- actions
    private boolean waitForShotATag() {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < TAG_CHECK_TIME) {
            if (Double.isFinite(limelight.limeScanPosX(SHOT_A_TAG_ID))) {
                return true;
            }
            tick();
        }
        return false;
    }

    private void intakeOn() {
        intake.setIntakeMotor(INTAKE_POWER);
    }

    private void intakeOff() {
        intake.setIntakeMotor(0);
    }

    /** Follow a path and block until it finishes or times out. */
    private void drive(Path path) {
        if (isStopRequested()) return;
        follower.follow(path);
        timer.reset();
        do {
            tick();
        } while (opModeIsActive() && follower.isBusy() && timer.seconds() < DRIVE_TIMEOUT);
    }

    /** Aim the chassis while spinning up and feeding. */
    private void shoot(double velocity, int tagId) {
        if (isStopRequested()) return;
        limelightAim.reset();
        flywheel.setTargetVelocity(velocity);
        timer.reset();
        try {
            boolean ready = false;
            while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT) {
                double horizontalError = aimAtTag(tagId);
                tick();
                if (atTargetVelocity() && (!Double.isFinite(horizontalError)
                        || Math.abs(horizontalError) <= AIM_TOLERANCE_DEGREES)) {
                    ready = true;
                    break;
                }
            }
            if (!ready || !opModeIsActive()) {
                return;
            }

            blocker.setPosition(RobotConstants.BLOCKER_OPEN);
            intakeOn();
            timer.reset();
            while (opModeIsActive() && timer.seconds() < FEED_TIME) {
                aimAtTag(tagId);
                tick();
            }
        } finally {
            stopShooter();
            limelightAim.reset();
            setAimRotation(0);
        }
    }

    private double aimAtTag(int tagId) {
        double horizontalError = limelight.limeScanPosX(tagId);
        setAimRotation(limelightAim.update(horizontalError));
        telemetry.addData("Aim Tag", tagId);
        telemetry.addData("Aim Error", horizontalError);
        return horizontalError;
    }

    private void setAimRotation(double rotation) {
        ManualDrive.driveOrHold(
                follower,
                ManualDrive.fieldCentric(0, 0, rotation, follower.pose().heading())
        );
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
        telemetry.addData("targClose", limelight.tagDistance(SHOT_B_TAG_ID));
        telemetry.addData("targFar", limelight.tagDistance(SHOT_B_TAG_ID));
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

    private void savePoseToBlackboard() {
        Pose pose = follower.pose();

        blackboard.put("x", pose.x());
        blackboard.put("y", pose.y());
        blackboard.put("heading", Math.toDegrees(pose.heading()));
        blackboard.put("yawPos", 0.0);
    }
}
