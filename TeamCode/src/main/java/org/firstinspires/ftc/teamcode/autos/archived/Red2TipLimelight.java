package org.firstinspires.ftc.teamcode.autos.archived;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.utils.Limelight;
import org.firstinspires.ftc.teamcode.autos.utils.LimelightAim;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

/** Red-side counterpart to Blue2TipLimelight. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@Autonomous(name = "Red2TipLimelight", group = "Autonomous")
public class Red2TipLimelight extends LinearOpMode {

    private Follower follower;

    // ---------------------------------------------------------------- shooter settings
    private static final double VELOCITY_A = 2160;   // TODO tune for shoot spot A
    private static final double VELOCITY_B = 2130;   // TODO tune for shoot spot B
    private static final double VELOCITY_TOLERANCE = 200;
    private static final int SHOT_A_TAG_ID = 35;
    private static final int SHOT_B_TAG_ID = 32;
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
    private final FlowerIntake flower = new FlowerIntake();
    private final Limelight limelight = new Limelight();
    private final LimelightAim limelightAim = new LimelightAim();

    private final ElapsedTime timer = new ElapsedTime();
    private String step = "INIT";

    // ---------------------------------------------------------------- main sequence
    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(AutoPoses.START_POSE_FAR_RED);

        flywheel.init(
                hardwareMap,
                RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection
        );
        blocker.init(hardwareMap);
        intake.init(hardwareMap);
        limelight.init(hardwareMap);

        // Map the Flower intake servo before the FLOWER step commands it.
        flower.init(hardwareMap);
        flower.setPosition(RobotConstants.FLOWER_UP);

        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intake.setIntakeMotor(0);
        flywheel.stop();

        telemetry.addLine("Tip Hive Red Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        try {
            // 1. preload into the upper hive from the start spot
            step = "SHOOT PRELOAD";
            drive(line(AutoPoses.START_POSE_FAR_RED, AutoPoses.RED_SHOT_A));
            shoot(VELOCITY_A, SHOT_A_TAG_ID);

            // 2. garden: along the bottom wall, intake while sweeping the 4 pollen
            step = "GARDEN";
            drive(line(AutoPoses.RED_SHOT_A, AutoPoses.RED_GARDEN_START));
            intakeOn();
            drive(line(AutoPoses.RED_GARDEN_START, AutoPoses.RED_GARDEN_END).with(Constants.foresightConfig.maxPathSpeed.at(0.40)));
            drive(line(AutoPoses.RED_GARDEN_END, AutoPoses.RED_GARDEN_END1).with(Constants.foresightConfig.maxPathSpeed.at(0.4)));
            hold(.5);

            // 3. Return to shot A and look for the red Hive tag for this side.
            step = "CHECK SHOT A TAG";
            driveThrough(AutoPoses.RED_GARDEN_END1, AutoPoses.RED_LIMELIGHT_SHOT_A_APPROACH, AutoPoses.RED_SHOT_A);
            boolean tagVisible = waitForShotATag();
            if (isStopRequested()) return;
            if (tagVisible) {
                step = "SHOOT GARDEN POLLEN AT A";
                shoot(VELOCITY_A, SHOT_A_TAG_ID);
            }

            step = "CROSS TO B SIDE";
            drive(line(follower.pose(), AutoPoses.RED_HIVE_CROSSING));
            if (tagVisible) {
                step = "FLOWER LINEUP";
                drive(line(AutoPoses.RED_HIVE_CROSSING, AutoPoses.RED_TOP_FLOWER_APPROACH));
            } else {
                step = "SHOOT GARDEN POLLEN AT B";
                drive(line(AutoPoses.RED_HIVE_CROSSING, AutoPoses.RED_SHOT_B));
                shoot(VELOCITY_B, SHOT_B_TAG_ID);

                step = "FLOWER LINEUP";
                driveThrough(follower.pose(), AutoPoses.RED_TOP_FLOWER_TURN, AutoPoses.RED_TOP_FLOWER_APPROACH);
            }

            // 4. Both routes are lined up for the straight drive under the Flower.
            step = "FLOWER APPROACH";
            flower.setPosition(RobotConstants.FLOWER_DOWN);
            hold(.5);
            drive(line(AutoPoses.RED_TOP_FLOWER_APPROACH, AutoPoses.RED_TOP_FLOWER_PICKUP).with(Constants.foresightConfig.maxPathSpeed.at(0.40)));

            step = "FLOWER INTAKE";
            intakeOn();
            hold(FLOWER_INTAKE_TIME);
            intakeOff();

            // Back out with the servo down, then raise it once clear of the Flower.
            step = "FLOWER RETREAT";
            drive(line(AutoPoses.RED_TOP_FLOWER_PICKUP, AutoPoses.RED_TOP_FLOWER_RETREAT));
            flower.setPosition(RobotConstants.FLOWER_UP);

            // 5. Back up to the approach pose before turning toward shot B.
            step = "SHOOT B AGAIN";
            driveThrough(AutoPoses.RED_TOP_FLOWER_RETREAT, AutoPoses.RED_TOP_FLOWER_APPROACH, AutoPoses.RED_TOP_FLOWER_TURN, AutoPoses.RED_SHOT_B);
            shoot(VELOCITY_B, SHOT_B_TAG_ID);

            // 6. park in red loading zone
            step = "PARK";
            driveThrough(AutoPoses.RED_SHOT_B, AutoPoses.RED_LOADING_VIA, AutoPoses.RED_LOADING_ZONE);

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
        double horizontalError = -limelight.limeScanPosX(tagId);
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

        blackboard.put("isRed", true);
        blackboard.put("x", pose.x());
        blackboard.put("y", pose.y());
        blackboard.put("heading", Math.toDegrees(pose.heading()));
        blackboard.put("yawPos", 0.0);
    }
}
