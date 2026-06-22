package org.firstinspires.ftc.teamcode.Zenith.PedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PredictiveBrakingCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(18.815)
            .headingPIDFCoefficients(new PIDFCoefficients(3, 0, 0.01, 0)) // might be pid
//            .translationalPIDFCoefficients(new PIDFCoefficients(0.5, 0, 0.04, 0)) // PID
//            .forwardZeroPowerAcceleration(-37.584) //PID
//            .lateralZeroPowerAcceleration(-72.743) //PID
//            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.025,0.0,0.00001,0.6,0.01)) //PID
//            .centripetalScaling(0.0005); //PID

            //PB
            .predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(0.08, 0.045074, 0.0026656))
                //p: 0.05~0.3 --> increase if the robot wants to maximize holding strength and accuracy, decrease if the robot wants to be smoother or sooner deceleration
            .centripetalScaling(0);
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("mFR")
            .rightRearMotorName("mBR")
            .leftRearMotorName("mBL")
            .leftFrontMotorName("mFL")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(66.825)
            .yVelocity(45.717);
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-4.0188)
            .strafePodX(-6.855797)
            .yawScalar(0.9999479)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

    public static PathConstraints pathConstraints = new PathConstraints(0.97 /*parametric end constraint*/, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
