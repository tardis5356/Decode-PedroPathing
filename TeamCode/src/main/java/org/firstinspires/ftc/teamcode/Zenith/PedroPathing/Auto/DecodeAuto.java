package org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Auto;

import android.util.Log;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.GlobalVariables;
import org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Subsystems.Turret;

import java.util.Set;

@Autonomous(name = "Decode Auto"
        , group = "Autonomous"
        , preselectTeleOp = "Decode Teleop" // TODO: readd preselect
)

//@Disabled

public class DecodeAuto extends OpMode {


    private Follower follower;
    private Turret turret;

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();
follower = Constants.createFollower(hardwareMap);
turret = new Turret(hardwareMap);
        GlobalVariables.aColor = "blue";

    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        follower.setStartingPose(new Pose(48, 9, Math.toRadians(180)));

        AutoTrajectories trajectories = new AutoTrajectories(follower);
        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                new FollowPathCommand(follower,trajectories.Cycle1),
                        new FollowPathCommand(follower,trajectories.Cycle2),
                        new FollowPathCommand(follower,trajectories.Cycle3)
                )
        );
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        follower.update();
turret.updateTurretTracking(follower, telemetry);
    }

}
