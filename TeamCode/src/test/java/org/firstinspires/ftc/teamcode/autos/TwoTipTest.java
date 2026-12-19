package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.SoloTele;
import org.firstinspires.ftc.teamcode.Tele;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

// runs the real TwoTip on fake hardware
public class TwoTipTest {
    final Map<String, Double> written = new HashMap<>();
    final List<String> drives = new ArrayList<>(), intake = new ArrayList<>(), gate = new ArrayList<>(), flower = new ArrayList<>();
    final Pose startRed = Tele.startRed, startBlue = Tele.startBlue;
    final Telemetry telemetry = device(Telemetry.class, "telemetry");
    TwoTip auto;
    Path lastPath;
    Pose2D pose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0);
    double startTurret;
    final double gateMs = Intake.gateMs, transferMs = Intake.transferMs;

    // the auto times below are written for these
    @Before
    public void setUp() {
        Intake.gateMs = 100;
        Intake.transferMs = 1000;
    }

    <T> T device(Class<T> type, String name) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (proxy, method, args) -> {
            if (args != null && args[args.length - 1] instanceof Double)
                written.put(name, (Double) args[args.length - 1]);
            Class<?> returned = method.getReturnType();
            if (returned == double.class) return method.getName().equals("getDistance") ? 100.0 : 0.0;
            if (returned == boolean.class) return false;
            if (returned == int.class) return 0;
            return null;
        }));
    }

    class Pinpoint extends GoBildaPinpointDriver {
        Pinpoint() {
            super(device(I2cDeviceSynchSimple.class, "i2c"), false);
        }

        @Override
        public void update() {
        }

        @Override
        public void setPosition(Pose2D position) {
            pose = position;
        }

        @Override
        public double getPosX(DistanceUnit unit) {
            return pose.getX(unit);
        }

        @Override
        public double getPosY(DistanceUnit unit) {
            return pose.getY(unit);
        }

        @Override
        public double getHeading(AngleUnit unit) {
            return pose.getHeading(unit);
        }

        @Override
        public double getVelX(DistanceUnit unit) {
            return 0;
        }

        @Override
        public double getVelY(DistanceUnit unit) {
            return 0;
        }

        @Override
        public double getHeadingVelocity(UnnormalizedAngleUnit unit) {
            return 0;
        }
    }

    HardwareMap hardwareMap() {
        return new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                if (type == GoBildaPinpointDriver.class)
                    return type.cast(new Pinpoint());
                if (type == ServoImplEx.class)
                    return type.cast(new ServoImplEx(device(ServoControllerEx.class, name), 0, null));
                return device((Class<T>) type, name);
            }

            @Override
            public <T> List<T> getAll(Class<? extends T> type) {
                return Collections.emptyList();
            }
        };
    }

    TwoTip create(Alliance alliance) {
        return new TwoTip(alliance);
    }

    void init(Alliance alliance) {
        Timer.now = 0;
        auto = create(alliance);
        auto.gamepad1 = new Gamepad();
        auto.telemetry = telemetry;
        auto.hardwareMap = hardwareMap();
        auto.init();
    }

    void run() {
        for (int ms = 0; ms < 5000; ms++) {
            auto.init_loop();
            Timer.now += 1_000_000;
        }
        for (String motor : new String[]{"lf", "lb", "rf", "rb", "flywheel2", "intake", "transfer"})
            assertEquals(motor + " before start", 0, written.getOrDefault(motor, 0.0), 0);

        for (int ms = 0; ms < 30000; ms++) {
            auto.loop();
            Path path = auto.robot.follower.currentPath();
            if (path != null && path != lastPath)
                drives.add(String.format(Locale.US, "%.2f %s", seconds(ms), name(path.endPose())));
            lastPath = path;
            track(intake, ms, auto.robot.intake.mode);
            track(gate, ms, written.get("gate") == Intake.gateOpen ? "open" : "closed");
            track(flower, ms, written.get("flower") == Intake.flowerDown ? "down" : "up");
            if (ms == 2000)
                startTurret = written.get("leftTurret");
            Timer.now += 1_000_000;
        }
    }

    // to the nearest 0.05 s, so a loop or two of delay doesn't matter
    double seconds(int ms) {
        return Math.round(ms / 50.0) * 0.05;
    }

    void track(List<String> list, int ms, Object value) {
        if (list.isEmpty() || !list.get(list.size() - 1).endsWith(" " + value))
            list.add(String.format(Locale.US, "%.2f %s", seconds(ms), value));
    }

    String name(Pose end) {
        TwoTipPaths p = auto.paths;
        Pose[] poses = {p.cornerSetup, p.corner, p.flower1Setup, p.flower1, p.flower2Setup, p.flower2, p.score, p.park};
        String[] names = {"cornerSetup", "corner", "flower1Setup", "flower1", "flower2Setup", "flower2", "score", "park"};
        for (int i = 0; i < poses.length; i++)
            if (Math.hypot(poses[i].x() - end.x(), poses[i].y() - end.y()) < 1e-6)
                return names[i];
        return end.toString();
    }

    void assertTimes() {
        assertEquals(Arrays.asList(
                "3.75 cornerSetup", "5.25 corner", "6.75 score",
                "10.50 flower1Setup", "12.50 flower1", "14.50 score",
                "18.00 flower2Setup", "19.00 flower2", "22.00 score",
                "25.75 park"
        ), drives);
        assertEquals(Arrays.asList(
                "0.00 STOP",
                "2.35 TRANSFER", "3.35 IN",
                "9.75 STOP", "9.85 TRANSFER", "10.85 IN",
                "17.00 STOP", "17.10 TRANSFER", "18.10 IN",
                "25.00 STOP", "25.10 TRANSFER", "26.10 IN"
        ), intake);
        assertEquals(Arrays.asList(
                "0.00 closed",
                "2.25 open", "3.35 closed",
                "9.75 open", "10.85 closed",
                "17.00 open", "18.10 closed",
                "25.00 open", "26.10 closed"
        ), gate);
        assertEquals(Arrays.asList("0.00 up", "10.50 down"), flower);

        // the turret aims from Sunshine's fixed spots, the flywheel from where the robot is
        assertEquals(0.505 - 2.5873 / 355, startTurret, 1e-4);
        assertEquals(0.505 + 23.0149 / 355, written.get("leftTurret"), 1e-4);
        assertEquals(0.495 - 23.0149 / 355, written.get("rightTurret"), 1e-4);
        assertEquals(2099, auto.robot.shooter.target(), 0);
        assertEquals(1, written.get("flywheel2"), 0);
    }

    @After
    public void stop() {
        Scheduler.reset();
        Intake.gateMs = gateMs;
        Intake.transferMs = transferMs;
        Tele.startRed = startRed;
        Tele.startBlue = startBlue;
    }

    @Test
    public void red() {
        init(Alliance.RED);
        run();
        assertTimes();
    }

    @Test
    public void blue() {
        init(Alliance.BLUE);
        run();
        assertTimes();
    }

    void assertGivesUp(int lateMs, int timeoutMs, double x, double y) {
        init(Alliance.RED);
        auto.init_loop();
        for (int ms = 0; ms < timeoutMs + 100; ms++) {
            if (ms > lateMs)
                pose = new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, 270);
            auto.loop();
            if (ms == timeoutMs - 100)
                assertEquals("still driving", 1, Math.max(Math.abs(written.get("rb")), Math.abs(written.get("lb"))), 1e-6);
            Timer.now += 1_000_000;
        }
        for (String motor : new String[]{"lf", "lb", "rf", "rb"})
            assertEquals(motor, 0, written.get(motor), 0.05);
        auto.stop();
    }

    @Test
    public void lateDrivesGiveUp() {
        assertGivesUp(6850, 9750, 20, 35); // shoots from where it is
        assertGivesUp(14600, 17000, 25, 90);
        assertGivesUp(25850, 28750, 30, 126); // park
    }

    @Test
    public void lateShotStillCloses() {
        init(Alliance.RED);
        auto.stop();
        auto.schedule(auto.robot.shoot());
        auto.loop();
        assertEquals(Intake.gateOpen, written.get("gate"), 0);
        Timer.now += 2_000_000_000L; // one loop that hangs for 2 s
        for (int i = 0; i < 5; i++)
            auto.loop();
        assertEquals(Intake.gateClosed, written.get("gate"), 0);
        assertEquals(Intake.Mode.IN, auto.robot.intake.mode);
    }

    void initTele(Alliance alliance) {
        Tele tele = new SoloTele(alliance);
        tele.gamepad1 = new Gamepad();
        tele.gamepad2 = new Gamepad();
        tele.hardwareMap = hardwareMap();
        pose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0);
        try {
            tele.init();
        } catch (LinkageError e) {
            // Dashboard only loads on the robot, and Tele.init() gets it last
        }
    }

    void assertPose(double x, double y, double degrees) {
        assertEquals(x, pose.getX(DistanceUnit.INCH), 1e-9);
        assertEquals(y, pose.getY(DistanceUnit.INCH), 1e-9);
        assertEquals(Math.cos(Math.toRadians(degrees)), Math.cos(pose.getHeading(AngleUnit.RADIANS)), 1e-9);
        assertEquals(Math.sin(Math.toRadians(degrees)), Math.sin(pose.getHeading(AngleUnit.RADIANS)), 1e-9);
    }

    @Test
    public void teleStartsWhereAutoEnded() {
        for (Alliance alliance : Alliance.values()) {
            init(alliance);
            auto.loop();
            pose = new Pose2D(DistanceUnit.INCH, 20, 110, AngleUnit.DEGREES, 30);
            auto.loop();
            initTele(alliance);
            assertPose(20, 110, 30);
            auto.stop();
        }
    }

    @Test
    public void teleStartsParkedWithoutAuto() {
        initTele(Alliance.RED);
        assertPose(18, 112, 0);
        initTele(Alliance.BLUE);
        assertPose(123.5, 29.5, 180);
    }

    void assertStopsPushing(Alliance alliance, int startMs, double x, double y) {
        init(alliance);
        auto.init_loop();
        for (int ms = 0; ms < startMs + 1000; ms++) {
            if (ms > startMs + 100)
                pose = alliance == Alliance.RED
                        ? new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, 270)
                        : new Pose2D(DistanceUnit.INCH, 141.5 - x, 141.5 - y, AngleUnit.DEGREES, 90);
            auto.loop();
            if (ms == startMs + 200)
                assertEquals("pushing", 1, Math.abs(written.get("rb")), 1e-6);
            Timer.now += 1_000_000;
        }
        for (String motor : new String[]{"lf", "lb", "rf", "rb"})
            assertEquals(motor, 0, written.get(motor), 0.05);
        auto.stop();
    }

    @Test
    public void stopsPushingTheWall() {
        for (Alliance alliance : Alliance.values()) {
            assertStopsPushing(alliance, 5250, 6.6, 12); // corner
            assertStopsPushing(alliance, 14500, 37.5, 133.25); // score
        }
    }
}
