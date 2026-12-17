package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Detect frames in, ball positions and Pedro paths out:
 * start(); add(detect.capture(), pose) every loop until frames() >= scanFrames; positions(pose); paths(pose), driven in order.
 * Camera settings and mount live in Detect. Inches, degrees unless noted.
 */
@Config
public class Pickup {
    // ---- robot ----
    public static double robotLength = 14, robotWidth = 12.5;
    public static double intakeWidth = 10; // usable width: two balls are taken together when their gap is within intakeWidth - ballDiameter
    public static double intakeReach = 7; // robot center to where the intake grabs: half the 14 in robot length

    // ---- planner ----
    public static double ballDiameter = 2.85, ballCenterHeight = 1.425;
    public static double turnPenalty = 6.0; // cost per radian of heading change when choosing the ball order
    public static int maxBalls = 24; // only the nearest this many detections go to the planner (bounds the planning time)
    public static int capacity = 4; // balls the intake holds: the user's stated number, not a placeholder
    // Keep-in bound (inches, Pedro coordinates, field is 141.5 x 141.5): the WHOLE robot body (robotLength x robotWidth at the
    // heading it actually has) stays inside [boundMin + boundClearance, boundMax - boundClearance] on every point of the route.
    // Default = the whole field. e.g. boundMaxX = 70.75 keeps the robot on the low-x half. Balls the planner cannot collect with
    // the body inside the bound are skipped; a start pose already outside the bound gives an empty plan.
    // Keep boundClearance >= 0.5: the route is checked at its samples and the clearance absorbs the sag between them.
    public static double boundMinX = 0, boundMinY = 0, boundMaxX = 141.5, boundMaxY = 141.5;
    public static double boundClearance = 0.5;

    // ---- route ----
    public static double runIn = 6; // TUNE: straight inches before the ball reaches the intake, so the robot is square on
    public static double driveThrough = 2; // robot fact: must drive >= 2 in past each ball for a sure pickup (straight, past the ball)
    public static double rMin = 5; // TUNE: tightest turn radius (in) the route may use
    public static double approachSpeed = 0.75; // TUNE: fraction of vmax on the straight run-ins and slow pieces (0.5 = 20 in/s picked up fine but slow)

    // The planner's MODEL of the robot: the route is checked (no backing up, heading reaches the run-in heading in time) by
    // simulating a robot at these numbers, so the robot must really drive at them. path() enforces vmax on the Pedro
    // paths with maxVelocityConstraint (in/s, Foresight.coast): fast pieces are capped at vmax, slow pieces at
    // vmax * approachSpeed. Without the cap Constants.foresightConfig would drive ~79 in/s (maxAchievableForwardVelocity)
    // against the 40 modelled here, and the verified no-backing-up guarantee would not hold.
    // The no-backing-up guarantee also rests on these Pedro behaviours, none of which the planner can enforce:
    //  - heading: Pedro's heading control is a plain P loop on the interpolated heading, not rate limited, so the robot is
    //    assumed to track it at least as fast as turnRateDeg; a piece is accepted only if the simulated heading ends within
    //    END_LAG of the run-in heading and never points more than ~83 deg off the path direction.
    //  - drift: the localizer stays within a couple of inches, so the path corrections stay small.
    //  - speed: the vmax cap above, and the robot able to hold it around the tightest accepted curve (rMin).
    // If the robot backs up or crabs on a curve, lower vmax / turnRateDeg or raise rMin before anything else.
    // TUNE: accel and turnRateDeg are not enforced by Pedro; measure them on the robot and keep them at or below what it
    // really does (lower = safer, the planner then accepts fewer sharp turns). Keep vmax at or below the real top speed.
    public static double vmax = 40, accel = 80; // in/s, in/s^2
    // TUNE: sideways grip on curves (in/s^2, ~0.3 g). Each curve is capped at sqrt(this * its tightest radius): 30 in/s round a
    // 5 in loop slid wide and missed the balls. Driving a curve slower than the model only gives the heading more time.
    public static double maxSideAccel = 120;
    // a route that would loop round a tight cluster is split: a first route, back up straight (6 in steps, up to this far),
    // then a second route from there for the rest
    public static double backUpMax = 24;
    public static double turnRateDeg = 270; // deg/s

    // ---- scan / auto ----
    public static double settleMs = 500; // wait before each scan so vision settles
    public static int scanFrames = 1; // frames voted on per scan; try 3 if one-frame glare or missed balls show up
    public static double scanMinSeen = 0.5; // a ball must be in at least this fraction of them
    public static double scanMatchRadius = 2; // in: same ball across frames if within this
    public static double scanTimeoutMs = 2500; // plan with the frames seen so far after this; keep about 2x the Vision Test frame time
    public static double finishWaitMs = 1000; // max wait for the follower to stop after a pass
    public static double fullBeamMs = 250; // intake sensor blocked this long = intake full: stop driving (a passing ball blocks it ~0.1 s)
    public static double passTimeoutMs = 15000;
    public static int maxPasses = 5;
    public static double missRadius = 3; // a ball this close to an earlier target counts as missed
    public static double startX = 72, startY = 8, startHeadingDeg = 90; // PLACEHOLDER: real start pose

    private final Route.Params params = new Route.Params();
    private Impose impose;
    private List<double[]> balls = new ArrayList<>();
    private Route.Plan plan = null;
    private List<double[]> targets = new ArrayList<>(); // balls the last plan went for
    private List<double[]> others = new ArrayList<>(); // balls the last plan left alone
    private boolean fewerForClean = false; // the last plan dropped balls to avoid a looping route
    private Route.Plan second = null; // after plan: back up from backUpFrom to backUp, then this route through secondBalls
    private List<double[]> secondBalls = new ArrayList<>();
    private Pose backUpFrom = null, backUp = null;
    // planner calls that do not need each other's result run side by side: the hub's 4 cores are idle while it plans
    private static final ExecutorService planPool = Executors.newFixedThreadPool(3, job -> {
        Thread t = new Thread(job, "Pickup planner");
        t.setDaemon(true);
        return t;
    });
    private int missed = 0, collected = 0;
    private final List<List<double[]>> scanned = new ArrayList<>();
    private long lastFrameId = -1;

    public Pickup() {
        rebuild();
    }

    // takes the current settings (dashboard edits, the SDK calibration once the camera runs); start() calls it
    public void rebuild() {
        // Detect holds the SDK's webcam calibration once the camera has started; before that its fallback
        double[] k = Detect.calK, d = Detect.calD;
        double calW = Detect.calW, calH = Detect.calH;
        double frameW = Detect.frameW, frameH = Detect.frameH;
        if (frameW <= 0) {
            frameW = calW;
            frameH = calH;
        }
        impose = new Impose(k[0], k[4], k[2], k[5], calW, calH,
                d[0], d[1], d[2], d[3], d.length > 4 ? d[4] : 0,
                frameW, frameH,
                Detect.camForwardIn, Detect.camLeftIn, Detect.camHeightIn,
                Detect.camPitchDownDeg, Detect.camYawLeftDeg, ballCenterHeight);
        Route.Params p = params;
        p.intakeWidth = intakeWidth;
        p.intakeReach = intakeReach;
        p.robotLength = robotLength;
        p.robotWidth = robotWidth;
        p.ballDiameter = ballDiameter;
        p.turnPenalty = turnPenalty;
        p.boundMinX = boundMinX;
        p.boundMinY = boundMinY;
        p.boundMaxX = boundMaxX;
        p.boundMaxY = boundMaxY;
        p.boundClearance = boundClearance;
        p.runIn = runIn;
        p.driveThrough = driveThrough;
        p.rMin = rMin;
        p.approachSpeed = approachSpeed;
        p.vmax = vmax;
        p.accel = accel;
        p.turnRate = turnRateDeg * Math.PI / 180; // not Math.toRadians: keeps the numbers equal to the JS reference
    }

    // ---- scan ----

    /** Begin a scan: fresh settings, no frames. Call before detect.enable(). */
    public void start() {
        rebuild();
        scanned.clear();
        lastFrameId = -1;
    }

    /** Call every loop with detect.capture(); keeps the frame if it is a new one. Returns true when it did. */
    public boolean add(Detect.Frame frame, Pose robotPose) {
        if (frame == null || frame.id == lastFrameId) return false;
        lastFrameId = frame.id;
        scanned.add(localize(frame.balls, robotPose));
        return true;
    }

    public int frames() {
        return scanned.size();
    }

    /**
     * Ends the scan: the balls seen in at least scanMinSeen of the frames, as field Poses (Pedro inches). Heading = bearing
     * from robotPose to the ball. Also works out which of the last path's targets were collected or missed.
     * No frame since start() (timeout, camera hiccup): returns an empty list and counts nothing, since the
     * targets were not seen gone, just not looked at.
     */
    public List<Pose> positions(Pose robotPose) {
        if (scanned.isEmpty()) return new ArrayList<>();
        int minFrames = Math.max(1, (int) Math.ceil(scanMinSeen * scanned.size()));
        accept(Impose.vote(scanned, scanMatchRadius, minFrames), robotPose);
        List<Pose> out = new ArrayList<>();
        for (double[] b : balls) out.add(new Pose(b[0], b[1], Math.atan2(b[1] - robotPose.y(), b[0] - robotPose.x())));
        return out;
    }

    private List<double[]> localize(List<Detect.Ball> detected, Pose robotPose) {
        List<double[]> local = new ArrayList<>();
        for (Detect.Ball b : detected) {
            double[] p = impose.project(b.x, b.y);
            if (p != null) local.add(p);
        }
        return Impose.localize(local, robotPose.x(), robotPose.y(), robotPose.heading(),
                Impose.fieldSize, ballDiameter / 2, ballDiameter);
    }

    private void accept(List<double[]> field, Pose robotPose) {
        // a target seen again next to where it was is a miss; the rest of the targets are in the intake.
        // One seen ball explains at most one target, and a seen ball that is really an earlier non-target neighbour
        // (balls can touch, closer than missRadius) is not a miss.
        boolean[] claimed = new boolean[field.size()];
        List<double[]> order = new ArrayList<>(); // {target index, ball index, distance}
        for (int ti = 0; ti < targets.size(); ti++) {
            double[] t = targets.get(ti);
            for (int bi = 0; bi < field.size(); bi++) {
                double[] b = field.get(bi);
                double d = Math.hypot(b[0] - t[0], b[1] - t[1]);
                if (d > missRadius) continue;
                boolean neighbour = false;
                for (double[] o : others) if (Math.hypot(b[0] - o[0], b[1] - o[1]) < d) neighbour = true;
                if (!neighbour) order.add(new double[] {ti, bi, d});
            }
        }
        java.util.Collections.sort(order, new java.util.Comparator<double[]>() {
            @Override
            public int compare(double[] p, double[] q) {
                return Double.compare(p[2], q[2]);
            }
        });
        boolean[] targetMissed = new boolean[targets.size()];
        missed = 0;
        for (double[] m : order) {
            int ti = (int) m[0], bi = (int) m[1];
            if (targetMissed[ti] || claimed[bi]) continue;
            targetMissed[ti] = true;
            claimed[bi] = true;
            missed++;
        }
        collected += targets.size() - missed;
        others = new ArrayList<>();
        targets = new ArrayList<>();
        // pathological ball counts: keep only the nearest few, the route is for the best 4 anyway
        final double rx = robotPose.x(), ry = robotPose.y();
        if (field.size() > maxBalls) {
            java.util.Collections.sort(field, new java.util.Comparator<double[]>() {
                @Override
                public int compare(double[] p, double[] q) {
                    return Double.compare(Math.hypot(p[0] - rx, p[1] - ry), Math.hypot(q[0] - rx, q[1] - ry));
                }
            });
            field = new ArrayList<>(field.subList(0, maxBalls));
        }
        balls = field;
        plan = null;
    }

    // ---- plan + path ----

    /**
     * Plans from start through the best balls of the last positions() (room left in the intake). Drive the paths one after
     * the other: one route, or route, straight back-up, second route. Empty if there is nothing to drive.
     */
    public List<Path> paths(Pose start) {
        plan(start);
        List<Path> out = new ArrayList<>();
        Path first = path(plan, start);
        if (first != null) out.add(first);
        if (second != null) {
            out.add(Paths.line(backUpFrom, backUp).constant(backUp)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(vmax * approachSpeed)));
            Path rest = path(second, backUp);
            if (rest != null) out.add(rest);
        }
        return out;
    }

    // plans only for the room left in the intake
    public Route.Plan plan(Pose start) {
        int room = remaining();
        // the first routes of a split (fewer balls) start now, beside the full plan; only used if the full route loops
        List<Future<Route.Plan>> firsts = new ArrayList<>();
        for (int k = Math.min(room, balls.size()) - 1; k >= 1; k--) firsts.add(planAsync(start, balls, k));
        params.capacity = room;
        plan = Route.plan(start.x(), start.y(), start.heading(), balls, params);
        fewerForClean = false;
        second = null;
        secondBalls = new ArrayList<>();
        // a looping route round a tight cluster went wide and missed every ball on the robot
        if (plan.loops > 0) split(start, room, plan.chosen.length, firsts);
        for (Future<Route.Plan> f : firsts) f.cancel(false); // not needed (any still running finishes on its own)
        targets = new ArrayList<>();
        others = new ArrayList<>();
        boolean[] chosen = new boolean[balls.size()];
        for (int id : plan.chosen) {
            targets.add(balls.get(id));
            chosen[id] = true;
        }
        if (second != null) for (int id : second.chosen) targets.add(secondBalls.get(id));
        for (int i = 0; i < balls.size(); i++) if (!chosen[i] && !targets.contains(balls.get(i))) others.add(balls.get(i));
        return plan;
    }

    // Replaces the looping plan with: the most balls a route without loops takes, back up straight, a second route without
    // loops from there for the rest. No such split: only the first route (fewer balls), the next scan gets the rest.
    // firsts: the plans for room - 1, room - 2, ... 1 balls.
    private void split(Pose start, int room, int want, List<Future<Route.Plan>> firsts) {
        Route.Plan fallback = null;
        for (Future<Route.Plan> f : firsts) {
            Route.Plan first = get(f);
            if (first.loops > 0 || first.empty()) continue;
            if (fallback == null) fallback = first;
            List<Route.Segment> segs = Route.buildSegments(first, start.x(), start.y(), start.heading(), params);
            Route.Segment end = segs.get(segs.size() - 1);
            boolean[] taken = new boolean[balls.size()];
            for (int id : first.chosen) taken[id] = true;
            List<double[]> rest = new ArrayList<>();
            for (int i = 0; i < balls.size(); i++) if (!taken[i]) rest.add(balls.get(i));
            // every back-up short of one that would push a ball (farther pushes it too), planned side by side, shortest first
            double c = Math.cos(end.h1), s = Math.sin(end.h1);
            List<Pose> froms = new ArrayList<>();
            List<Future<Route.Plan>> nexts = new ArrayList<>();
            for (double d = 6; d <= backUpMax && !backUpHits(end.x1, end.y1, c, s, d, rest); d += 6) {
                Pose from = new Pose(end.x1 - d * c, end.y1 - d * s, end.h1);
                froms.add(from);
                nexts.add(planAsync(from, rest, room - first.chosen.length));
            }
            for (int j = 0; j < nexts.size(); j++) {
                Route.Plan next = get(nexts.get(j));
                if (next.reason.equals("start outside bound")) break; // farther is outside too
                if (next.loops == 0 && first.chosen.length + next.chosen.length >= want) {
                    plan = first;
                    second = next;
                    secondBalls = rest;
                    backUpFrom = new Pose(end.x1, end.y1, end.h1);
                    backUp = froms.get(j);
                    for (Future<Route.Plan> n : nexts) n.cancel(false);
                    return;
                }
            }
        }
        if (fallback != null) {
            plan = fallback;
            fewerForClean = true;
        }
    }

    private Future<Route.Plan> planAsync(final Pose from, final List<double[]> to, int capacity) {
        final Route.Params q = params.copy(capacity);
        return planPool.submit(() -> Route.plan(from.x(), from.y(), from.heading(), to, q));
    }

    private static Route.Plan get(Future<Route.Plan> f) {
        try {
            return f.get();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new RuntimeException(e);
        } catch (ExecutionException e) {
            throw new RuntimeException(e.getCause());
        }
    }

    // the robot body (centred on the pose) backing up d along -(c, s) would push one of these balls
    private static boolean backUpHits(double x, double y, double c, double s, double d, List<double[]> balls) {
        double r = ballDiameter / 2;
        for (double[] b : balls) {
            double along = (b[0] - x) * c + (b[1] - y) * s, side = -(b[0] - x) * s + (b[1] - y) * c;
            if (Math.abs(side) < robotWidth / 2 + r && along < 0 && along > -(robotLength / 2 + d + r)) return true;
        }
        return false;
    }

    // one compound path through every stop, or null if there is nothing to drive. Bezier pieces take their heading from the
    // tangent or linear(h0, h1, endT); the straight run-ins keep the stop heading. No holds, turns or stops in between.
    public Path path(Route.Plan plan, Pose start) {
        List<Route.Segment> recs = Route.buildSegments(plan, start.x(), start.y(), start.heading(), params);
        List<Path> segs = new ArrayList<>();
        for (Route.Segment s : recs) {
            // Pedro's Line throws on zero length; a piece this short is already inside the previous one's end
            if (Math.hypot(s.x1 - s.x0, s.y1 - s.y0) < 1e-3) continue;
            Path p;
            if (s.mode == Route.Mode.CURVE) {
                // Bezier ignores pose headings; the poses just carry the points
                Path c = Paths.curve(new Pose(s.x0, s.y0, s.h0), new Pose(s.cx1, s.cy1, s.h0),
                        new Pose(s.cx2, s.cy2, s.h1), new Pose(s.x1, s.y1, s.h1));
                p = s.headingEndT > 0 ? c.linear(s.h0, s.h1, s.headingEndT) : c.tangent();
            } else {
                p = Paths.line(new Pose(s.x0, s.y0, s.h0), new Pose(s.x1, s.y1, s.h1))
                        .constant(new Pose(s.x1, s.y1, s.h1));
            }
            segs.add(capped(p, s));
        }
        if (segs.isEmpty()) return null;
        if (segs.size() == 1) return segs.get(0);
        return Paths.path(segs.toArray(new Path[0]));
    }

    // Pedro 3 Foresight.coast: targetVel = min(maxAchievable, maxPathSpeed * maxAchievable, maxVelocityConstraint). maxPathSpeed is
    // a fraction of the direction-dependent maxAchievableVelocity (79 forward, 59 strafe here), so it cannot give the planner's
    // fixed in/s; maxVelocityConstraint is in/s. Every piece is capped so the robot drives the speeds the planner verified.
    private Path capped(Path p, Route.Segment s) {
        double v = vmax * (s.slow ? approachSpeed : 1);
        if (s.mode == Route.Mode.CURVE) v = Math.min(v, Math.sqrt(maxSideAccel * minRadius(s)));
        return p.with(Constants.foresightConfig.maxVelocityConstraint.at(v));
    }

    // tightest radius of a cubic Bezier segment, sampled
    static double minRadius(Route.Segment s) {
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= 20; i++) {
            double t = i / 20.0, u = 1 - t;
            double dx = 3 * (u * u * (s.cx1 - s.x0) + 2 * u * t * (s.cx2 - s.cx1) + t * t * (s.x1 - s.cx2));
            double dy = 3 * (u * u * (s.cy1 - s.y0) + 2 * u * t * (s.cy2 - s.cy1) + t * t * (s.y1 - s.cy2));
            double ddx = 6 * (u * (s.cx2 - 2 * s.cx1 + s.x0) + t * (s.x1 - 2 * s.cx2 + s.cx1));
            double ddy = 6 * (u * (s.cy2 - 2 * s.cy1 + s.y0) + t * (s.y1 - 2 * s.cy2 + s.cy1));
            double cross = Math.abs(dx * ddy - dy * ddx), speed = Math.hypot(dx, dy);
            if (cross > 1e-9) best = Math.min(best, speed * speed * speed / cross);
        }
        return best;
    }

    // ---- state ----

    public List<double[]> balls() {
        return balls;
    }

    public int missed() {
        return missed;
    }

    public int collected() {
        return collected;
    }

    public int remaining() {
        return Math.max(0, capacity - collected);
    }

    public boolean full() {
        return remaining() == 0;
    }

    public String debug() {
        if (balls.isEmpty()) return "Balls: none";
        if (plan == null) return "Balls: " + balls.size() + " seen, no plan";
        if (second != null) return Route.describe(plan, balls) + String.format(java.util.Locale.US,
                "\nthen back up %.0f in (one route for all looped), second route:\n",
                Math.hypot(backUpFrom.x() - backUp.x(), backUpFrom.y() - backUp.y())) + Route.describe(second, secondBalls);
        return Route.describe(plan, balls) + (fewerForClean ? "\n(fewer balls: the route for more looped)" : "");
    }
}
