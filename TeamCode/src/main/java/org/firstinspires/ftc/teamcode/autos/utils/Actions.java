
package org.firstinspires.ftc.teamcode.autos.utils;

import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.utils.Limelight;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;

public class Actions {

    private static final double TAG_CHECK_TIME = 0.5;
    private static final double DRIVE_TIMEOUT = 8.0;
    private static final double SPINUP_TIMEOUT = 5.0;
    private static final double FEED_TIME = 3.0;

    private static final double AIM_TOLERANCE = 1.5;
    private static final double VELOCITY_TOLERANCE = 200;

    private static final double INTAKE_POWER = 1.0;
    private static final double FLOWER_INTAKE_TIME = 2.0;

    private final ElapsedTime timer = new ElapsedTime();
    ElapsedTime autoTimer = new ElapsedTime();

    private final Limelight limelight = new Limelight();
    private final LimelightAim limelightAim = new LimelightAim();

    private final Intake intake = new Intake();
    private final Blocker blocker = new Blocker();
    private final FlowerIntake flower = new FlowerIntake();

    private final VelocityMotor flywheel = new VelocityMotor(
            RobotConstants.tunedController,
            RobotConstants.dataFilterValue
    );

    private LinearOpMode opMode;
    private Follower follower;

    private boolean isRed;
    private boolean isClose;

    private String step = "INIT";
    private int aimedID = -1;
    private double aimError = Double.NaN;

    public void init(LinearOpMode opMode, Pose startPose,
                     boolean isRed) {

        this.opMode = opMode;
        this.isRed = isRed;

        HardwareMap hardwareMap = opMode.hardwareMap;

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        flywheel.init(
                hardwareMap,
                RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection
        );

        blocker.init(hardwareMap);
        intake.init(hardwareMap);
        flower.init(hardwareMap);
        limelight.init(hardwareMap);

        flowerUp();
        stopShooter();
    }

    public void drive(Path path) {
        drive(path, DRIVE_TIMEOUT);
    }

    public void drive(Path path, double timeout) {

        if (!isActive()) return;

        follower.follow(path);
        timer.reset();

        do {
            tick();
        } while (
                isActive()
                        && follower.isBusy()
                        && timer.seconds() < timeout
        );

        if (follower.isBusy()) {
            setAimRotation(0);
        }
    }

    public void driveThrough(Pose... route) {

        for (int i = 0; i < route.length - 1 && isActive(); i++) {
            drive(line(route[i], route[i + 1]));
        }
    }

    public void driveTo(Pose target) {
        drive(line(follower.pose(), target));
    }

    public Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    public void intakeOn() {
        intake.setIntakeMotor(INTAKE_POWER);
    }

    public void intakeOff() {
        intake.setIntakeMotor(0);
    }

    public void flowerUp() {
        flower.setPosition(RobotConstants.FLOWER_UP);
    }

    public void flowerDown() {
        flower.setPosition(RobotConstants.FLOWER_DOWN);
    }

    public void collectFlower(Pose pickup, Pose retreat) {

        if (!isActive()) return;

        flowerDown();
        hold(0.5);

        if (!isActive()) return;

        driveTo(pickup);

        if (!isActive()) return;

        intakeOn();
        hold(FLOWER_INTAKE_TIME);
        intakeOff();

        if (!isActive()) return;

        driveTo(retreat);
        flowerUp();
    }

    public void resetAutoTimer() {
        autoTimer.reset();
    }

    public double getAutoTime() {
        return autoTimer.seconds();
    }

    public boolean before(double deadline) {
        return opMode.opModeIsActive() && autoTimer.seconds() < deadline;
    }

    public boolean waitForAlliance(int tagId, double timeout, double deadline) {
        ElapsedTime wait = new ElapsedTime();
        while (before(deadline) && wait.seconds() < timeout) {
            if (waitForTag(tagId)) {
                return true;
            }

            opMode.idle();
        }
        return false;
    }

    public boolean waitForTag(int tagId) {

        timer.reset();

        while (isActive() && timer.seconds() < TAG_CHECK_TIME) {

            if (Double.isFinite(limelight.limeScanPosX(tagId))) {
                return true;
            }

            tick();
        }

        return false;
    }

    private double aimAtTag(int tagId) {

        aimedID = tagId;
        aimError = -limelight.limeScanPosX(tagId);

        if (Double.isFinite(aimError)) {
            setAimRotation(limelightAim.update(aimError));
        } else {
            limelightAim.reset();
            setAimRotation(0);
        }

        return aimError;
    }

    private void setAimRotation(double rotation) {

        ManualDrive.driveOrHold(
                follower,
                ManualDrive.fieldCentric(
                        0, 0, rotation,
                        follower.pose().heading()
                )
        );
    }

    // Shooting

    public void shoot(double velocity, int tagId) {

        if (!isActive()) return;

        limelightAim.reset();
        flywheel.setTargetVelocity(velocity);
        timer.reset();

        try {

            boolean ready = false;

            while (isActive() && timer.seconds() < SPINUP_TIMEOUT) {

                double error = aimAtTag(tagId);
                tick();

                if (atTargetVelocity() &&
                        (!Double.isFinite(error)
                                || Math.abs(error) <= AIM_TOLERANCE)) {

                    ready = true;
                    break;
                }
            }

            if (!ready || !isActive()) return;

            blocker.setPosition(RobotConstants.BLOCKER_OPEN);
            intakeOn();

            timer.reset();

            while (isActive() && timer.seconds() < FEED_TIME) {
                aimAtTag(tagId);
                tick();
            }

        } finally {

            stopShooter();
            limelightAim.reset();
            setAimRotation(0);
        }
    }

    private boolean atTargetVelocity() {

        return flywheel.getTargetVelocity() > 0
                && Math.abs(
                flywheel.getCurrVel()
                        - flywheel.getTargetVelocity()
        ) <= VELOCITY_TOLERANCE;
    }

    public void stopShooter() {

        blocker.setPosition(RobotConstants.BLOCKER_CLOSED);
        intakeOff();
        flywheel.stop();
    }

    public void hold(double seconds) {

        timer.reset();

        while (isActive() && timer.seconds() < seconds) {
            tick();
        }
    }

    private boolean isActive() {
        return opMode.opModeIsActive();
    }

    public void tick() {

        follower.update();
        flywheel.update();

        savePoseToBlackboard();

        opMode.telemetry.addData("Step", step);
        opMode.telemetry.addData("Alliance", isRed ? "RED" : "BLUE");

        opMode.telemetry.addData("Target Velocity",
                flywheel.getTargetVelocity());

        opMode.telemetry.addData("Current Velocity",
                flywheel.getCurrVel());

        opMode.telemetry.addData("X", follower.pose().x());
        opMode.telemetry.addData("Y", follower.pose().y());

        opMode.telemetry.addData("Heading",
                Math.toDegrees(follower.pose().heading()));

        opMode.telemetry.addData("Aim Tag", aimedID);
        opMode.telemetry.addData("Aim Error", aimError);

        opMode.telemetry.update();
        opMode.idle();
    }

    public void setAlliance(boolean isRed) {
        this.isRed = isRed;
    }

    public void setSide(boolean isClose) {
        this.isClose = isClose;
    }

    public void savePoseToBlackboard() {

        Pose pose = follower.pose();

        double x = pose.x();
        double y = pose.y();
        double heading = Math.toDegrees(pose.heading());

        if (isRed) {
            x = 144 - x;
            y = 144 - y;
            heading += 180;
        }

        heading = ((heading % 360) + 360) % 360;

        blackboard.put("isRed", isRed);
        blackboard.put("x", x);
        blackboard.put("y", y);
        blackboard.put("heading", heading);
        blackboard.put("yawPos", 0.0);
    }

    public void setStep(String step) {
        this.step = step;
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public Follower getFollower() {
        return follower;
    }

    public void stop() {

        stopShooter();
        setAimRotation(0);
        limelight.stop();
        savePoseToBlackboard();
    }
}