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

/** Starts at shot B and waits for the partner to tip the Hive. */
@Autonomous(name = "BlueAllianceClose", group = "Autonomous")
public class BlueAllianceClose extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose shootPoseB = poseFactory.of(84, 14, 90);
    private final Pose flowerTurnPose = poseFactory.of(84, 28, 90);
    private final Pose flowerApproachPose = poseFactory.of(95, 28, -90);
    private final Pose flowerPose = poseFactory.of(95, 18, -90);
    private final Pose flowerRetreatPose = poseFactory.of(95, 24, -90);
    private final Pose toLoadingVia = poseFactory.of(114, 36, 90);
    private final Pose loadingZonePose = poseFactory.of(133, 36, 90);

    private static final int SHOT_B_TAG_ID = 40;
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
        follower.setPose(shootPoseB);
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

            step = "WAIT FOR SHOT B TAG";
            if (waitForTagAndShoot() && autoTimer.seconds() < FLOWER_START_DEADLINE) {
                collectFlower();
                step = "WAIT FOR SHOT B TAG AGAIN";
                waitForTagAndShoot();
            }

            step = "PARK";
            driveThrough(AUTO_DEADLINE, follower.pose(), toLoadingVia, loadingZonePose);
        } finally {
            stopShooter();
            limelight.stop();
            savePoseToBlackboard();
        }
    }

    private boolean waitForTagAndShoot() {
        while (opModeIsActive() && autoTimer.seconds() < PARK_DEADLINE - FEED_TIME) {
            if (Double.isFinite(limelight.limeScanPosX(SHOT_B_TAG_ID))) {
                step = "SHOOT AT B";
                return shoot();
            }
            tick();
        }
        return false;
    }

    private void collectFlower() {
        double returnDeadline = PARK_DEADLINE - FEED_TIME;
        step = "FLOWER APPROACH";
        driveThrough(returnDeadline, follower.pose(), flowerTurnPose, flowerApproachPose, flowerPose);

        step = "FLOWER INTAKE";
        if (opModeIsActive() && autoTimer.seconds() < returnDeadline) {
            intakeOn();
            timer.reset();
            while (opModeIsActive() && timer.seconds() < FLOWER_INTAKE_TIME
                    && autoTimer.seconds() < returnDeadline) {
                tick();
            }
            intakeOff();
        }

        step = "RETURN TO SHOT B";
        driveThrough(returnDeadline, follower.pose(), flowerRetreatPose,
                flowerApproachPose, flowerTurnPose, shootPoseB);
    }

    private boolean shoot() {
        if (!opModeIsActive()) return false;
        limelightAim.reset();
        flywheel.setTargetVelocity(TARGET_VELOCITY);
        timer.reset();
        try {
            while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT
                    && autoTimer.seconds() < PARK_DEADLINE - FEED_TIME) {
                double error = aimAtShotB();
                tick();
                boolean aligned = Double.isFinite(error)
                        && Math.abs(error) <= AIM_TOLERANCE_DEGREES;
                if (atTargetVelocity() && aligned && opModeIsActive()) {
                    blocker.setPosition(RobotConstants.BLOCKER_OPEN);
                    intakeOn();
                    timer.reset();
                    while (opModeIsActive() && timer.seconds() < FEED_TIME
                            && autoTimer.seconds() < PARK_DEADLINE) {
                        aimAtShotB();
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

    private double aimAtShotB() {
        double error = limelight.limeScanPosX(SHOT_B_TAG_ID);
        setAimRotation(limelightAim.update(error));
        telemetry.addData("Shot B Tag Error", error);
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
