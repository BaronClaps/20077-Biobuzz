package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.Alliance;

@Config
public class AimTargets {
    public static double blueScoringX = 79.5, blueScoringY = 89.5;
    public static double blueAudienceX = 79.5, blueAudienceY = 49.5;
    public static double redScoringX = 62, redScoringY = 92;
    public static double redAudienceX = 62, redAudienceY = 52;

    public static Pose target(Alliance a, Pose currentPose) {
        if (a == Alliance.BLUE) {
            if (currentPose.y() >= 70.75) {
                return new Pose(blueScoringX, blueScoringY);
            } else {
                return new Pose(blueAudienceX, blueAudienceY);
            }
        } else {
            if (currentPose.y() >= 70.75) {
                return new Pose(redScoringX, redScoringY);
            } else {
                return new Pose(redAudienceX, redAudienceY);
            }
        }
    }
}
