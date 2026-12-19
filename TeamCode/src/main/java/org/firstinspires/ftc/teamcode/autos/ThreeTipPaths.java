package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.Alliance;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class ThreeTipPaths extends TwoTipPaths {

    public final Pose audienceScoreSetup, audienceScore, partnerSetup, partner;

    public ThreeTipPaths(Follower follower, Alliance alliance) {
        super(follower, alliance);

        audienceScoreSetup = poseFactory.of(62, 120, 90);
        audienceScore = poseFactory.of(62, 12, 90);

        partnerSetup = poseFactory.of(24, 48, 90);
        partner = poseFactory.of(4, 120, 90);
    }

    public CommandBuilder flower2AudienceScore() {
        return follow(follower,
                path(
                        line(flower2, audienceScoreSetup)
                                .linear(flower2, audienceScoreSetup),
                        line(audienceScoreSetup, audienceScore)
                                .linear(audienceScoreSetup, audienceScore)
                ));
    }

    public CommandBuilder partnerSetup() {
        return follow(follower,
                line(audienceScore, partnerSetup)
                        .linear(audienceScore, partnerSetup));
    }

    public CommandBuilder partner() {
        return follow(follower,
                line(partnerSetup, partner)
                        .linear(partnerSetup, partner));
    }

    public CommandBuilder partnerScore() {
        return follow(follower,
                line(partner, audienceScore)
                        .linear(partner, audienceScore));
    }
}
