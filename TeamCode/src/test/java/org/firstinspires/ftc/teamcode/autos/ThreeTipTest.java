package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.Test;

import java.util.Arrays;

// the same checks as TwoTipTest, on Three Tip's times
public class ThreeTipTest extends TwoTipTest {
    @Override
    TwoTip create(Alliance alliance) {
        return new ThreeTip(alliance);
    }

    @Override
    String name(Pose end) {
        ThreeTipPaths p = (ThreeTipPaths) auto.paths;
        Pose[] poses = {p.audienceScoreSetup, p.audienceScore, p.partnerSetup, p.partner};
        String[] names = {"audienceScoreSetup", "audienceScore", "partnerSetup", "partner"};
        for (int i = 0; i < poses.length; i++)
            if (Math.hypot(poses[i].x() - end.x(), poses[i].y() - end.y()) < 1e-6)
                return names[i];
        return super.name(end);
    }

    @Override
    void assertTimes() {
        assertEquals(Arrays.asList(
                "3.25 cornerSetup", "4.75 corner", "5.75 score",
                "9.50 flower1Setup", "11.50 flower1", "13.25 score",
                "16.50 flower2Setup", "17.50 flower2", "19.50 audienceScore",
                "22.75 partnerSetup", "23.75 partner", "26.00 audienceScore"
        ), drives);
        assertEquals(Arrays.asList(
                "0.00 STOP",
                "1.85 TRANSFER", "2.85 IN",
                "8.75 STOP", "8.85 TRANSFER", "9.85 IN",
                "15.75 STOP", "15.85 TRANSFER", "16.85 IN",
                "22.00 STOP", "22.10 TRANSFER", "23.10 IN",
                "28.50 STOP", "28.60 TRANSFER", "29.60 IN"
        ), intake);
        assertEquals(Arrays.asList(
                "0.00 closed",
                "1.75 open", "2.85 closed",
                "8.75 open", "9.85 closed",
                "15.75 open", "16.85 closed",
                "22.00 open", "23.10 closed",
                "28.50 open", "29.60 closed"
        ), gate);
        assertEquals(Arrays.asList("0.00 up", "9.50 down", "24.25 up"), flower);

        assertEquals(0.505 - 7.7201 / 355, startTurret, 1e-4);
        assertEquals(0.505 + 1.3884 / 355, written.get("leftTurret"), 1e-4);
        assertEquals(0.495 - 1.3884 / 355, written.get("rightTurret"), 1e-4);
        assertEquals(2099, auto.robot.shooter.target(), 0);
        assertEquals(1, written.get("flywheel2"), 0);
    }

    @Override
    @Test
    public void lateDrivesGiveUp() {
        assertGivesUp(5850, 8750, 20, 35);
        assertGivesUp(13350, 15750, 25, 90);
        assertGivesUp(26100, 28500, 30, 126);
    }

    @Override
    @Test
    public void stopsPushingTheWall() {
        for (Alliance alliance : Alliance.values()) {
            assertStopsPushing(alliance, 4750, 6.6, 12); // corner
            assertStopsPushing(alliance, 13250, 37.5, 133.25); // score
        }
    }
}
