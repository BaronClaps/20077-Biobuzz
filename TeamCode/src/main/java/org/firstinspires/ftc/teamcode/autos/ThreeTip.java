package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.CommandBuilder;

import org.firstinspires.ftc.teamcode.utils.Alliance;

// the last shot ends at 29.6 s, so there is no park
public class ThreeTip extends TwoTip {
    ThreeTipPaths three;

    public ThreeTip(Alliance alliance) {
        super(alliance);
    }

    @Override
    TwoTipPaths paths() {
        return three = new ThreeTipPaths(robot.follower, alliance);
    }

    @Override
    CommandBuilder routine() {
        return sequential(
                robot.intake.stop, // the first command starts in init, the rest wait for start
                instant(() -> {
                    robot.pose(three.start());
                    robot.aim(three.start());
                }),
                waitMs(1750),
                shoot(),
                waitMs(1500),
                deadline(waitMs(1500), three.cornerSetup(), robot.intake()),
                deadline(waitMs(1000), three.corner()),
                deadline(waitMs(3000), three.cornerScore(), instant(() -> robot.aim(three.aimScore))),
                shoot(),
                waitMs(750),
                deadline(waitMs(2000), three.flower1Setup(), robot.intake.lowerFlower),
                deadline(waitMs(1750), three.flower1()),
                deadline(waitMs(2500), three.flower1Score()),
                shoot(),
                waitMs(750),
                deadline(waitMs(1000), three.flower2Setup()),
                deadline(waitMs(2000), three.flower2(), robot.intake.lowerFlower),
                deadline(waitMs(2500), three.flower2AudienceScore(), instant(() -> robot.aim(three.audienceScore))),
                shoot(),
                waitMs(750),
                deadline(waitMs(1000), three.partnerSetup()),
                deadline(waitMs(2250), three.partner(), sequential(waitMs(500), robot.intake.raiseFlower)),
                deadline(waitMs(2500), three.partnerScore()),
                shoot()
        );
    }
}
