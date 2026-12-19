package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.Test;

import java.util.List;

public class TwoTipPathsTest {
    final Follower follower = new Follower(null, null, new Foresight(Constants.foresightConfig));
    final TwoTipPaths red = new TwoTipPaths(follower, Alliance.RED);
    final TwoTipPaths blue = new TwoTipPaths(follower, Alliance.BLUE);

    void assertHeading(double degrees, double heading) {
        assertEquals(0, Math.toDegrees(Angle.normalizeSigned(heading - Math.toRadians(degrees))), 1e-6);
    }

    void assertLastTurn(CommandBuilder command, double start, double middle, double end) {
        command.start();
        List<PathSegment> segments = follower.currentPath().getSegments();
        PathSegment last = segments.get(segments.size() - 1);
        assertHeading(start, last.heading(0));
        assertHeading(middle, last.heading(0.5));
        assertHeading(end, last.heading(1));
    }

    @Test
    public void halfTurnsGoLeft() {
        assertLastTurn(red.cornerSetup(), 90, 180, 270);
        assertLastTurn(red.flower2Setup(), 270, 0, 90);
        assertLastTurn(red.flower2Score(), 90, 180, 270);
        assertLastTurn(blue.cornerSetup(), 270, 0, 90);
        assertLastTurn(blue.flower2Setup(), 90, 180, 270);
        assertLastTurn(blue.flower2Score(), 270, 0, 90);
    }

    @Test
    public void cornerScoreHoldsHeading() {
        assertLastTurn(red.cornerScore(), 270, 270, 270);
        assertLastTurn(blue.cornerScore(), 90, 90, 90);
    }

    @Test
    public void blueMirrorsRed() {
        assertMirrored(red.start, blue.start);
        assertMirrored(red.cornerSetup, blue.cornerSetup);
        assertMirrored(red.corner, blue.corner);
        assertMirrored(red.flower1Setup, blue.flower1Setup);
        assertMirrored(red.flower1, blue.flower1);
        assertMirrored(red.flower2Setup, blue.flower2Setup);
        assertMirrored(red.flower2, blue.flower2);
        assertMirrored(red.score, blue.score);
        assertMirrored(red.park, blue.park);
    }

    void assertMirrored(Pose red, Pose blue) {
        assertEquals(141.5 - red.x(), blue.x(), 1e-9);
        assertEquals(141.5 - red.y(), blue.y(), 1e-9);
        assertHeading(Math.toDegrees(red.heading()) + 180, blue.heading());
    }
}
