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
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.utils.Limelight;
import org.firstinspires.ftc.teamcode.utils.LimelightAim;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

/** Shoots from A while the alliance partner works the opposite side of the Hive. */
@Autonomous(name = "BlueAllianceFar", group = "Autonomous")
public class BlueAllianceFar extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(144 - 54.5, 144 - 7.5, -90);
    private final Pose shootPoseA = startPose;
    private final Pose gardenStartPose = poseFactory.of(105, 135, 20);
    private final Pose gardenEndPose = poseFactory.of(132, 135, 20);
    private final Pose gardenToBVia1 = poseFactory.of(114, 118, 0);
    private final Pose gardenToBVia2 = poseFactory.of(114, 40, 90);
    private final Pose loadingZonePose = poseFactory.of(133, 44, 90);

    private final Pose shotAApproachPose = poseFactory.of(89.5, 118, -90);
    // East-wall Flower between the Blue Garden and the Blue Loading Zone.
    private final Pose flowerApproachPose = poseFactory.of(114, 96, 0);
    private final Pose flowerPose = poseFactory.of(125, 96, 0);

    private static final int SHOT_A_TAG_ID = 43;
    private static final double PARTNER_WAIT_TIMEOUT = 15.0;
    private static final double NO_TAG_WAIT_TIME = 3.0;
    private static final double PARK_DEADLINE = 23.0;
    private static final double FLOWER_START_DEADLINE = 16.0;
    private static final double AUTO_DEADLINE = 29.0;
    private static final double TARGET_VELOCITY = 2450;
    private static final double VELOCITY_TOLERANCE = 200;
    private static final double AIM_TOLERANCE_DEGREES = 1.5;
    private static final double SPINUP_TIMEOUT = 5.0;
    private static final double FEED_TIME = 3.0;
    private static final double FLOWER_INTAKE_TIME = 2.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double DRIVE_TIMEOUT = 8.0;

    private final VelocityMotor flywheel = new VelocityMotor(
            RobotConstants.tunedController, RobotConstants.dataFilterValue);
    private final Blocker blocker = new Blocker();
    private final Intake intake = new Intake();
    private final Limelight limelight = new Limelight();
    private final LimelightAim limelightAim = new LimelightAim();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private Follower follower;
    private String step = "INIT";

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        flywheel.init(hardwareMap, RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection);
        blocker.init(hardwareMap);
        intake.init(hardwareMap);
        limelight.init(hardwareMap);
        stopShooter();

        try {
            waitForStart();
            autoTimer.reset();
            if (!opModeIsActive()) return;

            step = "SHOOT PRELOAD";
            shoot(false);

            step = "GARDEN";
            drive(line(follower.pose(), gardenStartPose), PARK_DEADLINE);
            intakeOn();
            drive(line(gardenStartPose, gardenEndPose)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.30)), PARK_DEADLINE);
            intakeOff();

            step = "RETURN TO SHOT A";
            driveThrough(PARK_DEADLINE, follower.pose(), shotAApproachPose, shootPoseA);

            step = "CHECK HIVE AND WAIT FOR PARTNER";
            boolean gardenShot = waitAndShootGardenPollen();

            // Reach the east lane before choosing whether there is time for the Flower.
            step = "DRIVE TO EAST LANE";
            driveThrough(AUTO_DEADLINE, follower.pose(), shotAApproachPose, gardenToBVia1);
            if (gardenShot && autoTimer.seconds() < FLOWER_START_DEADLINE) {
                step = "COLLECT EAST WALL FLOWER";
                drive(line(follower.pose(), flowerApproachPose), PARK_DEADLINE);
                intakeOn();
                drive(line(flowerApproachPose, flowerPose), PARK_DEADLINE);
                timer.reset();
                while (opModeIsActive() && timer.seconds() < FLOWER_INTAKE_TIME
                        && autoTimer.seconds() < PARK_DEADLINE) {
                    tick();
                }
                intakeOff();
                drive(line(follower.pose(), flowerApproachPose), AUTO_DEADLINE);
            }

            step = "PARK";
            driveThrough(AUTO_DEADLINE, follower.pose(), gardenToBVia2, loadingZonePose);
        } finally {
            stopShooter();
            limelight.stop();
            savePoseToBlackboard();
        }
    }

    private boolean waitAndShootGardenPollen() {
        timer.reset();
        // Tag 43 is the existing Shot A cue that this side is available to shoot.
        while (opModeIsActive() && timer.seconds() < PARTNER_WAIT_TIMEOUT
                && autoTimer.seconds() < PARK_DEADLINE - FEED_TIME) {
            if (Double.isFinite(limelight.limeScanPosX(SHOT_A_TAG_ID))) {
                step = "SHOOT GARDEN POLLEN";
                return shoot(true);
            }
            if (timer.seconds() >= NO_TAG_WAIT_TIME) {
                step = "SHOOT GARDEN POLLEN WITHOUT TAG";
                return shoot(false);
            }
            tick();
        }
        return false;
    }

    private boolean shoot(boolean requireTag) {
        if (!opModeIsActive()) return false;
        limelightAim.reset();
        flywheel.setTargetVelocity(TARGET_VELOCITY);
        timer.reset();
        try {
            while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT
                    && autoTimer.seconds() < PARK_DEADLINE - FEED_TIME) {
                double error = aimAtShotA();
                tick();
                boolean aligned = Double.isFinite(error)
                        ? Math.abs(error) <= AIM_TOLERANCE_DEGREES : !requireTag;
                if (atTargetVelocity() && aligned && opModeIsActive()) {
                    blocker.setPosition(RobotConstants.BLOCKER_OPEN);
                    intakeOn();
                    timer.reset();
                    while (opModeIsActive() && timer.seconds() < FEED_TIME
                            && autoTimer.seconds() < PARK_DEADLINE) {
                        aimAtShotA();
                        tick();
                    }
                    return timer.seconds() >= FEED_TIME;
                }
            }
            return false;
        } finally {
            stopShooter();
            limelightAim.reset();
            setAimRotation(0);
        }
    }

    private double aimAtShotA() {
        double error = limelight.limeScanPosX(SHOT_A_TAG_ID);
        setAimRotation(limelightAim.update(error));
        telemetry.addData("Shot A Tag Error", error);
        return error;
    }

    private void driveThrough(double deadline, Pose... route) {
        for (int i = 0; i < route.length - 1 && opModeIsActive()
                && autoTimer.seconds() < deadline; i++) {
            drive(line(route[i], route[i + 1]), deadline);
        }
    }

    private void drive(Path path, double deadline) {
        if (!opModeIsActive() || autoTimer.seconds() >= deadline) return;
        follower.follow(path);
        timer.reset();
        do {
            tick();
        } while (opModeIsActive() && follower.isBusy() && timer.seconds() < DRIVE_TIMEOUT
                && autoTimer.seconds() < deadline);
        if (follower.isBusy()) {
            setAimRotation(0);
        }
    }

    private void tick() {
        follower.update();
        flywheel.update();
        savePoseToBlackboard();
        telemetry.addData("Step", step);
        telemetry.addData("Auto Time", autoTimer.seconds());
        telemetry.addData("Flywheel Velocity", flywheel.getCurrVel());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
        idle();
    }

    private void setAimRotation(double rotation) {
        ManualDrive.driveOrHold(
                follower,
                ManualDrive.fieldCentric(0, 0, rotation, follower.pose().heading())
        );
    }

    private boolean atTargetVelocity() {
        return flywheel.getTargetVelocity() > 0
                && Math.abs(flywheel.getCurrVel() - flywheel.getTargetVelocity()) <= VELOCITY_TOLERANCE;
    }

    private void stopShooter() {
        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intakeOff();
        flywheel.stop();
    }

    private void intakeOn() {
        intake.setIntakeMotor(INTAKE_POWER);
    }

    private void intakeOff() {
        intake.setIntakeMotor(0);
    }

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
