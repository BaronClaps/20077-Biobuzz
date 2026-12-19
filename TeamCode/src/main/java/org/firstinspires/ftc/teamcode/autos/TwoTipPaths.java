package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.utils.Alliance;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class TwoTipPaths {

    public final PoseFactory poseFactory;
    public final Follower follower;

    public final Pose start, cornerSetup, corner, flower1Setup, flower1, flower2Setup, flower2, score, park, aimStart, aimScore;

    public TwoTipPaths(Follower follower, Alliance alliance) {
        this.follower = follower;

        if (alliance == Alliance.RED) {
            poseFactory = PoseFactory.degrees();
        } else {
            poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        start = poseFactory.of(55, 9, 90);

        cornerSetup = poseFactory.of(8, 24, 270);
        corner = poseFactory.of(4, 12, 270);

        flower1Setup = poseFactory.of(24, 49.5, 180);
        flower1 = poseFactory.of(12, 49.5, 180);

        flower2Setup = poseFactory.of(49.5, 120, 90);
        flower2 = poseFactory.of(49.5, 134, 90);

        score = poseFactory.of(37.5, 136, 270);

        park = poseFactory.of(18, 112, 0);

        // the turret aims as if the robot were here, not from its pose
        aimStart = poseFactory.of(59, 9, 90);
        aimScore = poseFactory.of(40.5, 139, 270);
    }

    public Pose start() {
        return start;
    }

    public CommandBuilder cornerSetup() {
        return follow(follower,
                line(start, cornerSetup)
                        .heading(halfTurnLeft(start)));
    }

    public CommandBuilder corner() {
        return follow(follower,
                line(cornerSetup, corner)
                        .linear(cornerSetup, corner));
    }

    public CommandBuilder cornerScore() {
        return follow(follower,
                path(
                        line(corner, flower1Setup),
                        line(flower1Setup, score)
                ).constant(score));
    }

    public CommandBuilder flower1Setup() {
        return follow(follower,
                line(score, flower1Setup)
                        .linear(score, flower1Setup));
    }

    public CommandBuilder flower1() {
        return follow(follower,
                line(flower1Setup, flower1)
                        .linear(flower1Setup, flower1));
    }

    public CommandBuilder flower1Score() {
        return follow(follower,
                line(flower1, score)
                        .linear(flower1, score));
    }

    public CommandBuilder flower2Setup() {
        return follow(follower,
                line(score, flower2Setup)
                        .heading(halfTurnLeft(score)));
    }

    public CommandBuilder flower2() {
        return follow(follower,
                line(flower2Setup, flower2)
                        .linear(flower2Setup, flower2));
    }

    public CommandBuilder flower2Score() {
        return follow(follower,
                path(
                        line(flower2, flower2Setup)
                                .linear(flower2, flower2Setup),
                        line(flower2Setup, score)
                                .heading(halfTurnLeft(flower2Setup))
                ));
    }

    public CommandBuilder park() {
        return follow(follower,
                line(score, park)
                        .linear(score, park));
    }

    // linear and longLinear both turn right when the headings are exactly 180 apart
    private Interpolator halfTurnLeft(Pose from) {
        return (curve, t) -> from.heading() + Math.PI * t;
    }
}
