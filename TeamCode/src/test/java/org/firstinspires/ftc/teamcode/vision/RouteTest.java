package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The planner facts Pickup's split relies on, from two real layouts (robot at (72, 8) facing +y).
 * Run: gradlew :TeamCode:testDebugUnitTest
 */
public class RouteTest {
    static final double SX = 72, SY = 8, SH = Math.PI / 2;
    // video 3: four balls in a 7 in cluster; one route for all four loops round and missed every ball
    static final List<double[]> CLUSTER = Arrays.asList(new double[]{65.9, 28.4}, new double[]{69.3, 23.4},
            new double[]{62.5, 24.9}, new double[]{68.9, 30.8});
    // run 2: all four in one clean route
    static final List<double[]> SPREAD = Arrays.asList(new double[]{68.9, 34.6}, new double[]{65.0, 27.0},
            new double[]{69.2, 23.0}, new double[]{72.6, 29.1});

    static Route.Params params(int capacity) {
        Route.Params p = new Route.Params();
        p.approachSpeed = 0.75; // Pickup's value
        return p.copy(capacity);
    }

    @Test
    public void spreadLayoutTakesAllFourInOneRoute() {
        Route.Plan plan = Route.plan(SX, SY, SH, SPREAD, params(4));
        assertEquals(4, plan.chosen.length);
        assertEquals(0, plan.loops);
    }

    @Test
    public void clusterSplitsIntoTwoRoutesWithoutLoops() {
        assertTrue("one route for all four loops", Route.plan(SX, SY, SH, CLUSTER, params(4)).loops > 0);

        Route.Params two = params(2);
        Route.Plan first = Route.plan(SX, SY, SH, CLUSTER, two);
        assertArrayEquals(new int[]{1, 3}, first.chosen);
        assertEquals(0, first.loops);

        // back up 12 in straight from where the first route ends, then the other two side by side
        List<Route.Segment> segs = Route.buildSegments(first, SX, SY, SH, two);
        Route.Segment end = segs.get(segs.size() - 1);
        List<double[]> rest = new ArrayList<>(Arrays.asList(CLUSTER.get(0), CLUSTER.get(2)));
        Route.Plan second = Route.plan(end.x1 - 12 * Math.cos(end.h1), end.y1 - 12 * Math.sin(end.h1), end.h1, rest, params(2));
        assertEquals(2, second.chosen.length);
        assertEquals(0, second.loops);
    }
}
