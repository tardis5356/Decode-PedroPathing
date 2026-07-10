package org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems;


import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.MAX_TURRET_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_OFFSET_X;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_OFFSET_Y;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_RADIANS_PER_TICK;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_S;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TURRET_V;
import static org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.BotPositions.TurretAngle_kSMatrix;
import static org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase.getCurrentGameTagLibrary;

import static java.lang.Math.signum;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.FTCCoordinates;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Auto.Constants;
import org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Util.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;

public class Turret extends SubsystemBase {

    public static DcMotorEx mT;
    public static double turretOffset = 0;
    public static int manualOffset = 0;
    public static double turretError;
    public boolean mustWrap;

    public static double lastTurretError;

    public static int desiredTicks;
    private static double targetPositionTicks;
    private final VoltageSensor voltageSensor;
    public static double startingvoltage;
    public static TouchSensor lT, lT2;

    InterpolatingDoubleTreeMap CCWTurretAnglekS = new InterpolatingDoubleTreeMap();
    InterpolatingDoubleTreeMap CWTurretAnglekS = new InterpolatingDoubleTreeMap();
    public int desiredTagID;

    Pose pose = new Pose(0,0,Math.toRadians(0), FTCCoordinates.INSTANCE);

    private PIDController pidController;

       private SimpleMotorFeedforward feedforwardController;
    private double kF = 0.0;   // velocity gain
    private double kA = 0.0; //acceleration gain
    private double kS = 0.0;   // static gain
    private double lastTicks = 0;
    private double lastTime = 0;
    private double turretVelocityDegreesPerSec = 0;
    private double robotVelocityDegreesPerSec = 0;
    public static double turretToFieldAngularVelocity_Deg = 0;
    private ElapsedTime elapsedTime = new ElapsedTime();
    private ElapsedTime timeSinceWrapped = new ElapsedTime();
    private ElapsedTime timeFromLastTurretError = new ElapsedTime();
    private double motorPower;
    private boolean PIDDisabled = false;


    public Servo liT;
    public GoBildaPinpointDriver driver;


    public Turret(HardwareMap hardwareMap) {
        mT = hardwareMap.get(DcMotorEx.class, "mT");
        //lT = hardwareMap.get(TouchSensor.class, "lT");
        lT2 = hardwareMap.get(TouchSensor.class, "lT2");

        liT = hardwareMap.get(Servo.class, "liT");

        driver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        PIDDisabled = false;
        driver.setEncoderResolution(1 / 0.00197, DistanceUnit.INCH);

        mT.setDirection(DcMotorSimple.Direction.REVERSE);
        mT.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        mT.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        //Run without encoder because we don't want to use the firmware PID controller
        mT.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        for (int i = 0; i < TurretAngle_kSMatrix.length; i++) {
            CCWTurretAnglekS.put(TurretAngle_kSMatrix[i][0], TurretAngle_kSMatrix[i][1]);
            CWTurretAnglekS.put(TurretAngle_kSMatrix[i][0], TurretAngle_kSMatrix[i][2]);
        }

        pidController = new PIDController(BotPositions.TURRET_P, BotPositions.TURRET_I, BotPositions.TURRET_D);
//        pidController =  new PIDController(BotPositions.TURRET_P, BotPositions.TURRET_I, BotPositions.TURRET_D);
        feedforwardController = new SimpleMotorFeedforward(TURRET_S, TURRET_V);


        startingvoltage = voltageSensor.getVoltage();
        // pidController.setTolerance(BotPositions.TURRET_TOLERANCE);

        manualOffset = 0;
    }

    // === BASIC CONTROLS ===
    public static double getCurrentPosition() {
        return -mT.getCurrentPosition() + turretOffset;
    }

    public static double getTargetPosition() {
        return targetPositionTicks;
    }

    public static void setTargetPosition(double ticks) {
        targetPositionTicks = ticks;
    }

    @Override
    public void periodic() {

        // Run PID control if enabled

        //if (lT.isPressed()) {
//            turretOffset += mT.getCurrentPosition();
//        }

        //These values are to compensate for angular velocity of the robot when applying power to turret


        desiredTagID = (GlobalVariables.aColor.equals("red")) ? 24 : 20;
        turretError = (Math.abs(getCurrentPosition() - getTargetPosition()) / TURRET_TICKS_PER_DEGREE);


        pidController.setPID(BotPositions.TURRET_P, BotPositions.TURRET_I, BotPositions.TURRET_D);

        if (!PIDDisabled) {

            if (Math.abs(getCurrentPosition() - getTargetPosition()) / TURRET_TICKS_PER_DEGREE > TURRET_TOLERANCE_DEG) {
                motorPower = pidController.calculate(getCurrentPosition(), targetPositionTicks);
            } else motorPower = 0;

        } else motorPower = 0;
//            if (Math.abs(getCurrentPosition() - getTargetPosition())/ TURRET_TICKS_PER_DEGREE > TURRET_TOLERANCE_DEG){
//            motorPower = pidController.calculate(getCurrentPosition(), 0);
//        }else motorPower = 0;

//set the kS according to the turret theta

        if (signum(motorPower) > 0) {
            kS = CCWTurretAnglekS.get(getTurretThetaDEG());
        } else if (signum(motorPower) < 0) {
            kS = -CWTurretAnglekS.get(getTurretThetaDEG());
        } else {
            kS = 0;
        }

//+ motor power is CCW
        mT.setPower((motorPower + signum(motorPower) * TURRET_S) * (12 / voltageSensor.getVoltage()));


    }

    public double getCurrentMotorPower() {
        return motorPower;
    }

    public double getTurretThetaRAD() {
        return (getCurrentPosition() * TURRET_RADIANS_PER_TICK);
    }

    public double getTurretThetaDEG() {
        return (getCurrentPosition() / TURRET_TICKS_PER_DEGREE);
    }

    public double getTurretErrorDEG() {
        return (desiredTicks - getCurrentPosition()) / TURRET_TICKS_PER_DEGREE;
    }

    public void disablePID() {
        PIDDisabled = true;
    }

    public void enablePID() {
        PIDDisabled = false;
    }

    public void updateTurretToFieldAngularVelocity_Deg(MecanumDrive drive) {
        turretVelocityDegreesPerSec = mT.getVelocity() / TURRET_TICKS_PER_DEGREE;
        robotVelocityDegreesPerSec = driver.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

//        double robotX = drive.localizer.getPose().position.x;
//        double robotY = drive.localizer.getPose().position.y;
//        double robotHeadingRad = drive.localizer.getPose().heading.toDouble();
//
//        double turretFieldX = robotX + Math.cos(robotHeadingRad) * TURRET_OFFSET_X - Math.sin(robotHeadingRad) * TURRET_OFFSET_Y;
//        double turretFieldY = robotY + Math.sin(robotHeadingRad) * TURRET_OFFSET_X + Math.cos(robotHeadingRad) * TURRET_OFFSET_Y;
//
//
//
//        double targetTagXOffset = 4 /*8*/, targetTagYOffset = 7/*7*/;
//
//        Pose2d targetAprilTagPos = vectorFToPose2d(getCurrentGameTagLibrary().lookupTag(desiredTagID).fieldPosition, 0);
//        double goalX = targetAprilTagPos.position.x + (signum(targetAprilTagPos.position.x) * targetTagXOffset);
//        double goalY = targetAprilTagPos.position.y + (signum(targetAprilTagPos.position.y) * targetTagYOffset);
//
//        // === Compute turret tracking ===
//        double robotXVelocity = driver.getVelX(DistanceUnit.INCH);
//        double robotYVelocity =  driver.getVelY(DistanceUnit.INCH);

//        double turretXYAngularVelocity_Rad =
//                Math.atan2(goalY - turretFieldY, goalX - turretFieldX)
//                - Math.atan2(goalY - (turretFieldY - robotYVelocity), goalX - (turretFieldY- robotXVelocity)) ;

        // GlobalVariables.distanceFromTarget = Math.hypot(goalY -turretFieldY - robotYVelocity, goalX - turretFieldY - robotXVelocity) + 6 - CAMERA_RADIUS;

        turretToFieldAngularVelocity_Deg = turretVelocityDegreesPerSec - robotVelocityDegreesPerSec; // + Math.toDegrees(turretXYAngularVelocity_Rad);


    }

    // === TRACKING TO APRILTAG (with offset) ===
    public void updateTurretTracking(Follower follower, Telemetry telemetry) {

        // === CONFIG ===
        double targetTagXOffset = 4;
        double targetTagYOffset = 7;

        // === GET APRILTAG FIELD POSITION (Pedro format) ===
        AprilTagMetadata tag = getCurrentGameTagLibrary().lookupTag(desiredTagID);

        double tagX = tag.fieldPosition.get(0);
        double tagY = tag.fieldPosition.get(1);

        // === APPLY OFFSET ===
        double goalX = tagX + Math.signum(tagX) * targetTagXOffset;
        double goalY = tagY + Math.signum(tagY) * targetTagYOffset;


        // === GET ROBOT POSE FROM PEDRO LOCALIZER ===
        double robotX = follower.getPose().getX();    // Pedro stores raw doubles
        double robotY = follower.getPose().getY();
        double robotHeadingRad = follower.getPose().getHeading();

        // === COMPUTE TURRET WORLD POSITION ===
        double turretFieldX =
                robotX + Math.cos(robotHeadingRad) * TURRET_OFFSET_X
                        - Math.sin(robotHeadingRad) * TURRET_OFFSET_Y;

        double turretFieldY =
                robotY + Math.sin(robotHeadingRad) * TURRET_OFFSET_X
                        + Math.cos(robotHeadingRad) * TURRET_OFFSET_Y;

        // === DESIRED FIELD ANGLE TO TARGET ===
        double desiredFieldTurretAngleRAD =
                Math.atan2(goalY - turretFieldY, goalX - turretFieldX) + Math.PI;

        // === CONVERT FIELD ANGLE → ROBOT-RELATIVE TURRET ANGLE ===
        double desiredTurretOnBotAngleRAD = (desiredFieldTurretAngleRAD - robotHeadingRad) % (2 * Math.PI);

        // === LIMIT TO MAX TURRET ANGLE (avoid cable wrap) ===
        if (desiredTurretOnBotAngleRAD > Math.toRadians(MAX_TURRET_ANGLE_DEG)) {
            desiredTurretOnBotAngleRAD -= 2 * Math.PI;
        }

        // === CONVERT TO TICKS ===
        desiredTicks = (int) Math.round(desiredTurretOnBotAngleRAD / TURRET_RADIANS_PER_TICK)
                + manualOffset;

        setTargetPosition(desiredTicks);

        // === UPDATE GLOBAL DISTANCE ===
        GlobalVariables.distanceFromTarget =
                Math.hypot(goalY - turretFieldY, goalX - turretFieldX);

        // === TELEMETRY ===
        telemetry.addData("Desired Turret On Field Theta:", desiredFieldTurretAngleRAD);
        telemetry.addData("Turret Theta (deg) Current Error",
                "%.2f   %.2f",
                Math.toDegrees(getTurretThetaRAD()),
                (getCurrentPosition() - desiredTicks) / TURRET_TICKS_PER_DEGREE);

        telemetry.addData("TurretError",
                (desiredTicks - getCurrentPosition()) / TURRET_TICKS_PER_DEGREE);
    }

    public void aprilTagTracking(Camera camera, Telemetry telemetry) {
        GlobalVariables.distanceFromTarget = camera.getDistance();
        desiredTicks = (int) Math.round((camera.getBearing() * TURRET_TICKS_PER_DEGREE) + getCurrentPosition());
    }

    // === FLIP MANAGEMENT ===


    // === ANGLE UTILITY ===
    private double unwrapAngle(double currentAngle, double lastAngle) {
        double delta = currentAngle - lastAngle;
        while (delta <= -Math.PI) delta += 2.0 * Math.PI;
        while (delta > Math.PI) delta -= 2.0 * Math.PI;
        return lastAngle + delta;
    }
}
