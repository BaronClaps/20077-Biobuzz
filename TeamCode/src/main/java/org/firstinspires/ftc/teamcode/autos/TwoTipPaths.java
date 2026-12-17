package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class TwoTipPaths {

    public final PoseFactory poseFactory;
    public final Follower follower;

    public final Pose start, spike, spikeScoreControl, parkControl1, flower1, flower1Control1, flower1Control2, flower2, flower2Control1, flower2Control2, scan, score, parkControl2, park;

    public TwoTipPaths(Follower follower, Alliance alliance) {
        this.follower = follower;

        if (alliance == Alliance.BLUE) {
            poseFactory = PoseFactory.degrees();
        } else {
            poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        start = poseFactory.of(88.75+23.622, 134.5, 0);

        spike = poseFactory.of(135, 134.5, 0);

        spikeScoreControl = poseFactory.of(112, 100, 90);

        flower1 = poseFactory.of(95, 11.5, 270);
        flower1Control1 = poseFactory.of(112, 40, 0);
        flower1Control2 = poseFactory.of(92, 40, 0);

        flower2 = poseFactory.of(130.5, 94.33, 0);
        flower2Control1 = poseFactory.of(115, 40, 0);
        flower2Control2 = poseFactory.of(112, 96, 0);

        scan = poseFactory.of(96, 27, 90);
        score = poseFactory.of(112, 11.5, 90);

        parkControl1 = poseFactory.of(127, 115, 90);
        parkControl2 = poseFactory.of(112, 50, 90);
        park = poseFactory.of(127, 44,  90);
    }

    public Pose start() {
        return start;
    }

    public CommandBuilder spike() {
        return follow(follower,
                line(start, spike)
                        .linear(start, spike)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.25), Constants.foresightConfig.brakeAtEnd.at(false)));
    }

    public CommandBuilder spikeShoot() {
        return follow(follower,
                curve(spike, spikeScoreControl, score)
                        .linear(spike, score));
    }

    public CommandBuilder flower1() {
        return follow(follower,
                Paths.curve(score, flower1Control1, flower1Control2, flower1)
                        .linear(score, flower1, 0.4));
    }

    public CommandBuilder flower1Shoot() {
        return follow(follower,
                line(flower1, score)
                        .heading(Interpolator.longLinear(flower1, score)));
    }

    public CommandBuilder flower2() {
        return follow(follower,
                Paths.curve(
                        score,
                        flower2Control1,
                        flower2Control2,
                        flower2
                ).linear(score, flower2)
                        .with(Constants.foresightConfig.brakeAtEnd.at(false)));
    }

//    public CommandBuilder scan() {
//        return follow(follower,
//                line(flower2, scan)
//                        .linear(flower2, scan));
//    }

    public CommandBuilder score() {
        return follow(follower,
                line(flower2, score)
                        .linear(flower2, score));
    }

    public CommandBuilder scanPark() {
        return follow(follower,
                line(scan, park)
                        .constant(park));
    }

    public CommandBuilder park1() {
        return follow(follower,
                Paths.curve(spike, parkControl1, park)
                        .linear(spike, park));
    }

    public CommandBuilder park2() {
        return follow(follower,
                Paths.curve(score, parkControl2, park)
                        .linear(score, park));
    }
}