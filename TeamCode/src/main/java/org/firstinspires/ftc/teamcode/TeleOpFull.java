package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subcomponents.Blocker;
import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.subcomponents.Intake;
import org.firstinspires.ftc.teamcode.subcomponents.Odometry;
import org.firstinspires.ftc.teamcode.subcomponents.Shooter;
import org.firstinspires.ftc.teamcode.utils.Limelight;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.TylerMath;
import org.firstinspires.ftc.teamcode.utils.Vector2D;
import org.firstinspires.ftc.teamcode.utils.VelocityMotor;
import org.firstinspires.ftc.teamcode.utils.VelocityTuner;

import java.util.List;

@TeleOp (name = "TeleOpFull", group = "full")
public class TeleOpFull extends OpMode {

    List<LynxModule> allHubs;

    JoinedTelemetry pTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

    ElapsedTime et = new ElapsedTime();
    Pose2D initPose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);

    Odometry odometry = new Odometry();
    Limelight limelight = new Limelight();

    VelocityTuner flywheelVelocity = new VelocityTuner(.35, -23.69, 2535.84);

    Shooter shooter = new Shooter(
            new VelocityMotor(RobotConstants.tunedController, RobotConstants.dataFilterValue),
            new Blocker(),
            new Intake(),
            1.5,
            odometry,
            limelight
    );

    FlowerIntake flowerIntake = new FlowerIntake();

    public IMU imu;

    IMU.Parameters parameters = new IMU.Parameters(
            new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP
            )
    );

    double yawOffset = 90;
    double coefficient;

    double intakeSpeed = 0;
    double targVel = 2450;

    private static final double lockTolerance = 100;
    private boolean velocityLocked;
    private double velocityDistance;

    int velocityTagID;
    double velocityTagDistance;

    int targ1;
    int targ2;

    String[] color = {"blue", "red"};

    boolean isBlackBoardPos = true;
    boolean isRed = false;
    boolean isClose =true;


    public enum YawTrack {
        ODO, IMU
    }

    YawTrack yawTrack = YawTrack.ODO;

    @Override
    public void init() {
        initRobot();
    }

    @Override
    public void start() {
        super.start();
        et.reset();



        if (isBlackBoardPos && blackboard.get("x") != null && blackboard.get("y") != null && blackboard.get("heading") != null && blackboard.get("yawPos") != null) {
            initPose = new Pose2D(
                    DistanceUnit.INCH,
                    (double) blackboard.get("x"),
                    (double) blackboard.get("y"),
                    AngleUnit.DEGREES,
                    TylerMath.wrap(((double) blackboard.get("heading")), -180, 180));
            isRed = (boolean) blackboard.get("isRed");
        } else {
            if (!isRed) {
                if (isClose) initPose = new Pose2D(DistanceUnit.INCH, 84, 7.5, AngleUnit.DEGREES, 90);
                else initPose = new Pose2D(DistanceUnit.INCH, 89.5, 136.5, AngleUnit.DEGREES, 270);


            } else {
                //18/2,15.5/2,0
                if (isClose) initPose = new Pose2D(DistanceUnit.INCH, 54.5, 7.5, AngleUnit.DEGREES, 90);
                else initPose = new Pose2D(DistanceUnit.INCH, 60, 136.5, AngleUnit.DEGREES, 270);
            }
        }

        targ1 = isRed ? 35 : 40;
        targ2 = isRed ? 32 : 43;
        shooter.setTargets(targ1, targ2);
        odometry.setPose(initPose);

        if (!isRed) {
            yawOffset = -180;
        } else {
            yawOffset = 0;
        }
    }

    @Override
    public void loop() {

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        //speed coef.
        if (gamepad1.right_trigger_pressed) {
            coefficient = 0.35;
        }
        else {
            coefficient = 1;
        }

        //reset imu
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) {
            odometry.resetHeading(0);

            imu.resetYaw();
            imu.initialize(parameters);
        }


        double yaw;
        //retrieve robot yaw and control robot w/ joysticks
        if (yawTrack == YawTrack.IMU) {
            YawPitchRollAngles robotOrientation = imu.getRobotYawPitchRollAngles();
            yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
        }
        else {
            yaw = odometry.getYaw();
        }

        if (gamepad2.dpadLeftWasPressed()) {
            if (yawTrack == YawTrack.ODO) {
                yawTrack = YawTrack.IMU;

            }
            else if (yawTrack == YawTrack.IMU) {
                yawTrack = YawTrack.ODO;

            }
        }


        //set shooter
        shooter.toggleMode(gamepad1.backWasPressed());

//        if (odometry.side()) {
//            targVel = flywheelVelocity.getVelocity(limelight, targ2);
//        } else {
//            targVel = flywheelVelocity.getVelocity(limelight, targ1);
//        }

//        if (flywheelVelocity.getVelocity(limelight, targ1) == 2450) {
//            targVel = flywheelVelocity.getVelocity(limelight, targ2);
//        }
//        else {
//            targVel = flywheelVelocity.getVelocity(limelight, targ1);
//        }


        boolean fireHeld = gamepad1.a;
        double goalDistance = shooter.goalDist(isRed);
        if (!fireHeld) {
            velocityLocked = false;
        }
        if (!velocityLocked) {
            velocityDistance = goalDistance;
            targVel = flywheelVelocity.getVelocity(velocityDistance);
        }

        if (fireHeld && shooter.getTargVel() > 0 && Math.abs(shooter.getVelocity() - targVel) <= lockTolerance) {
            velocityLocked = true;
        }

        shooter.control(targVel, gamepad1.a);
//        shooter.control(2250, gamepad1.a);
        double rotation = gamepad1.right_stick_x;

        if (shooter.shouldAim()) {
            rotation = shooter.aim(odometry.side());
        }
        else {
            shooter.resetAim();
        }

        if (gamepad1.dpadDownWasPressed() || gamepad1.leftTriggerWasPressed()) {
            flowerIntake.setPosition(RobotConstants.FLOWER_DOWN);
        }
        if (gamepad1.dpadUpWasPressed()) {
            flowerIntake.setPosition(RobotConstants.FLOWER_UP);
        }


        shooter.setIntake(gamepad1.right_bumper, gamepad1.left_bumper);
        shooter.update();


        odometry.updateControl(gamepad1.left_stick_x, gamepad1.left_stick_y, rotation, isRed, coefficient);


        pTelemetry.addData("goalDist", shooter.goalDist(isRed));
        pTelemetry.addData("x", odometry.getPose().x());
        pTelemetry.addData("y", odometry.getPose().y());
        pTelemetry.addData("yaw mode", yawTrack);
        pTelemetry.addData("yaw", yaw);
        pTelemetry.addData("shooter mode", shooter.getMode());
        pTelemetry.addData("shooter state", shooter.getState());
        pTelemetry.addData("targVel", shooter.getTargVel());
        pTelemetry.addData("currentVel", shooter.getVelocity());
        pTelemetry.addData("targClose", targ1);
        pTelemetry.addData("targFar", targ2);
        pTelemetry.addData("tx", shooter.getTx(odometry.side()));
        pTelemetry.addData("intakeSpeed", intakeSpeed);
        pTelemetry.addData("shooterPower", shooter.getAppliedPower());
        pTelemetry.addData("odometry Golf Dist", velocityDistance);
//        pTelemetry.addData("DistanceClose", limelight.tagDistance(targ1));
//        pTelemetry.addData("DistanceFar", limelight.tagDistance(targ2));

        pTelemetry.update();
    }


    void initRobot() {
        //hardware mapping expansion hub, imu
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        imu = hardwareMap.get(IMU.class, "imu");
        odometry.init(hardwareMap);

        //class init
        shooter.init(
                hardwareMap,
                RobotConstants.pollenSpinnerName,
                RobotConstants.pollenSpinnerDirection,
                targ1, targ2
        );
        flowerIntake.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        //blackboard + side switching
        isRed = (boolean) blackboard.get("isRed");
        int colorNum = isRed ? 1 : 0;


        pTelemetry.addData("team", color[colorNum]);
        pTelemetry.addData("is close", isClose);
        pTelemetry.addData("is black board pos", isBlackBoardPos);
        pTelemetry.addData("x", blackboard.get("x"));
        pTelemetry.addData("y", blackboard.get("y"));
        pTelemetry.addData("heading", blackboard.get("heading"));
        pTelemetry.addData("turret heading", blackboard.get("yawPos"));

        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) isRed = !isRed;
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) isClose = !isClose;
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) isBlackBoardPos = !isBlackBoardPos;

        pTelemetry.update();
    }
}
