package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;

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
import org.firstinspires.ftc.teamcode.Tele;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.After;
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
    final Pose teleStart = Tele.start;
    TwoTip auto;
    Path lastPath;
    Pose2D pose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0);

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

    void init(Alliance alliance) {
        Timer.now = 0;
        auto = new TwoTip(alliance);
        auto.gamepad1 = new Gamepad();
        auto.telemetry = device(Telemetry.class, "telemetry");
        auto.hardwareMap = new HardwareMap(null, null) {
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
                drives.add(String.format(Locale.US, "%.1f %s", ms / 1000.0, name(path.endPose())));
            lastPath = path;
            track(intake, ms, auto.robot.intake.mode);
            track(gate, ms, written.get("gate") == Intake.gateOpen ? "open" : "closed");
            track(flower, ms, written.get("flower") == Intake.flowerDown ? "down" : "up");
            Timer.now += 1_000_000;
        }
    }

    void track(List<String> list, int ms, Object value) {
        if (list.isEmpty() || !list.get(list.size() - 1).endsWith(" " + value))
            list.add(String.format(Locale.US, "%.1f %s", ms / 1000.0, value));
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
                "3.0 cornerSetup", "4.5 corner", "7.5 score",
                "12.0 flower1Setup", "14.0 flower1", "16.0 score",
                "19.5 flower2Setup", "20.5 flower2", "22.5 score",
                "26.5 park"
        ), drives);
        assertEquals(Arrays.asList(
                "0.0 STOP",
                "1.5 TRANSFER", "2.5 IN",
                "11.0 STOP", "11.0 TRANSFER", "12.0 IN",
                "18.5 STOP", "18.5 TRANSFER", "19.5 IN",
                "25.5 STOP", "25.5 TRANSFER", "26.5 IN"
        ), intake);
        assertEquals(Arrays.asList(
                "0.0 closed",
                "1.5 open", "2.5 closed",
                "11.0 open", "12.0 closed",
                "18.5 open", "19.5 closed",
                "25.5 open", "26.5 closed"
        ), gate);
        assertEquals(Arrays.asList("0.0 up", "12.0 down"), flower);
    }

    @After
    public void stop() {
        auto.stop();
        Tele.start = teleStart;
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

    @Test
    public void savesPoseForTele() {
        init(Alliance.RED);
        auto.loop();
        pose = new Pose2D(DistanceUnit.INCH, 20, 110, AngleUnit.DEGREES, 30);
        auto.loop();
        auto.stop();
        assertEquals(20, Tele.start.x(), 1e-9);
        assertEquals(110, Tele.start.y(), 1e-9);
        assertEquals(30, Math.toDegrees(Tele.start.heading()), 1e-9);
    }

    @Test
    public void keepsPoseWhenStoppedBeforeInit() {
        auto = new TwoTip(Alliance.RED);
        auto.stop();
        assertEquals(teleStart, Tele.start);
    }
}
