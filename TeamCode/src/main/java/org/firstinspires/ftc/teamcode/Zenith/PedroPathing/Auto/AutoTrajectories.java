package org.firstinspires.ftc.teamcode.Zenith.PedroPathing.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;


public class AutoTrajectories {
    public static PathChain Cycle1;
    public static PathChain Cycle2;
    public static PathChain Cycle3;

    public AutoTrajectories(Follower follower) {
        Cycle1 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(48.000, 9.000),
                                new Pose(48.000, 39.000),
                                new Pose(12.000, 36.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                new Pose(12.000, 36.000),
                                new Pose(51.000, 15.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Cycle2 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(51.000, 15.000),
                                new Pose(48.000, 60.000),
                                new Pose(18.000, 60.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                new Pose(18.000, 60.000),
                                new Pose(60.000, 72.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Cycle3 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(60.000, 72.000),
                                new Pose(48.000, 84.000),
                                new Pose(30.000, 81.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                new Pose(30.000, 81.000),
                                new Pose(45.000, 87.000)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();
    }
}







