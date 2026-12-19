package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Light;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.After;
import org.junit.AfterClass;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TestName;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.TreeMap;

// runs the real Tele loop on fake hardware; every hardware write lands in build/tele-trace.txt
public class TeleIntakeTest {
    static final Map<String, List<String>> traces = new TreeMap<>();

    @Rule
    public TestName name = new TestName();
    final Map<String, Object> last = new HashMap<>();
    final List<String> trace = new ArrayList<>();
    final Gamepad pad1 = new Gamepad(), pad2 = new Gamepad();
    DrivePowers powers;
    double distance = 100;
    long loops = 0;
    int resets = 0;
    DrivePowers resetPowers;
    double resetFlywheel;
    Pose pending;
    Robot robot;
    Tele tele;
    final double gateMs = Intake.gateMs, transferMs = Intake.transferMs;

    // the timing tests below are written for these
    @Before
    public void setUp() {
        Intake.gateMs = 0;
        Intake.transferMs = 1000;
    }

    void start(Tele tele, Alliance alliance) throws Exception {
        Timer.now = 0;

        Map<String, Object> devices = new HashMap<>();
        HardwareMap hardwareMap = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String device) {
                return type.cast(devices.get(device));
            }
        };
        for (String motor : new String[]{"intake", "transfer", "flywheel2"})
            devices.put(motor, device(DcMotorEx.class, motor));
        for (String servo : new String[]{"gate", "flower", "light"})
            devices.put(servo, device(Servo.class, servo));
        devices.put("sensor", device(DistanceSensor.class, "sensor"));
        for (String servo : new String[]{"leftTurret", "rightTurret"})
            devices.put(servo, new ServoImplEx((ServoControllerEx) device(ServoControllerEx.class, servo), 0, null));

        Localizer localizer = new Localizer() {
            MotionState state = MotionState.zero();

            public void setPose(Pose pose) {
                state = state.withPose(pose);
            }

            public MotionState state() {
                return state;
            }

            public void update() {
                if (pending != null)
                    setPose(pending);
                pending = null;
            }

            public void reset() {
                resets++;
                resetPowers = powers;
                resetFlywheel = value("flywheel2.setPower");
            }
        };

        Drivetrain drivetrain = new Drivetrain() {
            public void drive(DrivePowers powers, boolean brake) {
                TeleIntakeTest.this.powers = powers;
            }

            public double maxScaling(DrivePowers a, DrivePowers b) {
                return 1;
            }

            public void stop() {
            }

            public void stop(boolean brake) {
            }

            public Map<String, Object> debug() {
                return Collections.emptyMap();
            }

            public double interpolateVelocity(double a, double b, double c) {
                return 0;
            }
        };

        Field unsafeField = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
        unsafeField.setAccessible(true);
        Object unsafe = unsafeField.get(null);
        robot = (Robot) unsafe.getClass().getMethod("allocateInstance", Class.class).invoke(unsafe, Robot.class);
        set(Robot.class, robot, "alliance", alliance);
        set(Robot.class, robot, "intake", new Intake(hardwareMap));
        set(Robot.class, robot, "shooter", new Shooter(hardwareMap));
        set(Robot.class, robot, "turret", new Turret(hardwareMap));
        set(Robot.class, robot, "follower", new Follower(localizer, drivetrain, new Foresight(Constants.foresightConfig)));
        set(Robot.class, robot, "light", new Light(hardwareMap));
        set(Robot.class, robot, "driveMotors", new LinkedHashMap<>());
        set(Robot.class, robot, "hubs", Collections.emptyList());
        set(Robot.class, robot, "loop", new Timer());

        robot.pose(alliance == Alliance.RED ? Tele.startRed : Tele.startBlue);

        this.tele = tele;
        tele.gamepad1 = new Gamepad();
        tele.gamepad2 = new Gamepad();
        set(Tele.class, tele, "robot", robot);
        set(Tele.class, tele, "telemetryM", new MultipleTelemetry());
        tele.controls();
        tele.start();
    }

    @After
    public void tearDown() {
        traces.put(name.getMethodName(), trace);
        Intake.gateMs = gateMs;
        Intake.transferMs = transferMs;
    }

    @AfterClass
    public static void write() throws IOException {
        List<String> lines = new ArrayList<>();
        for (Map.Entry<String, List<String>> entry : traces.entrySet()) {
            lines.add("== " + entry.getKey());
            lines.addAll(entry.getValue());
        }
        Files.createDirectories(Paths.get("build"));
        Files.write(Paths.get("build", "tele-trace.txt"), lines);
    }

    Object device(Class<?> type, String device) {
        return Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "getDistance":
                    return distance;
                case "hashCode":
                    return System.identityHashCode(proxy);
                case "equals":
                    return proxy == args[0];
                case "toString":
                case "getDeviceName":
                    return device;
            }
            if (method.getReturnType() == void.class && args != null && method.getName().startsWith("set"))
                record(device + "." + method.getName(), args[args.length - 1]);
            if (device.equals("gate"))
                Timer.now += 1_000_000L; // a servo write takes real time
            Class<?> type1 = method.getReturnType();
            if (type1 == boolean.class) return false;
            if (type1 == double.class) return 0.0;
            if (type1 == float.class) return 0f;
            if (type1 == long.class) return 0L;
            if (type1 == int.class) return 0;
            return null;
        });
    }

    void record(String key, Object value) {
        if (Objects.equals(last.get(key), value))
            return;
        last.put(key, value);
        trace.add(String.format("%6d %s=%s", loops * 10, key, value));
    }

    static void set(Class<?> owner, Object target, String field, Object value) throws Exception {
        Field f = owner.getDeclaredField(field);
        f.setAccessible(true);
        f.set(target, value);
    }

    void step() {
        Timer.now = ++loops * 10_000_000L;
        tele.gamepad1.copy(pad1);
        tele.gamepad2.copy(pad2);
        tele.loop();
    }

    void run(int ms) {
        for (int i = 0; i < ms / 10; i++)
            step();
    }

    void press(Gamepad pad, String button) throws Exception {
        Field f = Gamepad.class.getField(button);
        f.setBoolean(pad, true);
        step();
        f.setBoolean(pad, false);
        step();
    }

    void hold(int ms) {
        pad1.right_trigger = 1;
        run(ms);
        pad1.right_trigger = 0;
    }

    double value(String key) {
        return (double) last.getOrDefault(key, 0.0);
    }

    void assertIntake(double intake, double transfer, double gate) {
        assertEquals("intake power", intake, value("intake.setPower"), 1e-9);
        assertEquals("transfer power", transfer, value("transfer.setPower"), 1e-9);
        assertEquals("gate", gate, value("gate.setPosition"), 1e-9);
    }

    void assertStopped(double gate) {
        assertIntake(0, 0, gate);
    }

    void assertIn(double gate) {
        assertIntake(Intake.inIntakePower, Intake.inTransferPower, gate);
    }

    void assertOut(double gate) {
        assertIntake(Intake.outIntakePower, Intake.outTransferPower, gate);
    }

    void assertFeeding() {
        assertIntake(Intake.shootIntakePower, Intake.shootTransferPower, Intake.gateOpen);
    }

    void assertAim(double degrees, double velocity) {
        assertEquals("left turret", 0.505 + degrees / 355, value("leftTurret.setServoPosition"), 1e-4);
        assertEquals("right turret", 0.495 - degrees / 355, value("rightTurret.setServoPosition"), 1e-4);
        assertEquals("flywheel", velocity, robot.shooter.target(), 1e-9);
    }

    void assertDrive(double forward, double strafe, double turn) {
        assertEquals("forward", forward, powers.forward(), 1e-6);
        assertEquals("strafe", strafe, powers.strafe(), 1e-6);
        assertEquals("turn", turn, powers.turn(), 1e-6);
    }

    void assertPose(double x, double y, double degrees) {
        assertEquals("x", x, robot.pose().x(), 1e-9);
        assertEquals("y", y, robot.pose().y(), 1e-9);
        assertEquals("heading", Math.toRadians(degrees), robot.pose().heading(), 1e-9);
    }

    void assertLed(int r, int g, int b) {
        Gamepad.LedEffect.Step led = tele.gamepad1.ledQueue.poll().steps.get(0);
        assertEquals(r, led.r);
        assertEquals(g, led.g);
        assertEquals(b, led.b);
    }

    @Test
    public void holdThenRelease() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        press(pad1, "x");
        assertIn(Intake.gateClosed);
        for (int i = 0; i < 300; i++) {
            hold(10);
            assertStopped(Intake.gateOpen);
        }
        step();
        assertFeeding();
        run(1000);
        assertFeeding();
        step();
        assertIn(Intake.gateClosed);
        run(2000);
        assertIn(Intake.gateClosed);
    }

    @Test
    public void shootAgainWhileFeeding() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        hold(10);
        run(500);
        assertFeeding();
        hold(700);
        assertStopped(Intake.gateOpen);
        run(1010);
        assertFeeding();
        step();
        assertIn(Intake.gateClosed);
    }

    @Test
    public void intakeButtons() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        step();
        assertStopped(Intake.gateClosed);
        press(pad1, "x");
        assertIn(Intake.gateClosed);
        press(pad1, "x");
        assertStopped(Intake.gateClosed);
        press(pad1, "b");
        assertOut(Intake.gateClosed);
        press(pad1, "b");
        assertStopped(Intake.gateClosed);
        press(pad1, "x");
        assertIn(Intake.gateClosed);
        press(pad1, "b");
        assertOut(Intake.gateClosed);
    }

    @Test
    public void intakeButtonsWhileShooting() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        pad1.x = true;
        hold(10);
        pad1.x = false;
        step();
        assertFeeding();
        run(300);
        press(pad1, "x");
        assertFeeding();
        run(300);
        press(pad1, "b");
        assertFeeding();
        run(360);
        assertFeeding();
        step();
        assertIn(Intake.gateClosed);
    }

    @Test
    public void aimsOnlyWhileShooting() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        step();
        assertAim(0, 2134); // the flywheel follows the distance even when not shooting
        hold(500);
        assertAim(-24.32, 2134);
        robot.pose(new Pose(40, 30, 0));
        hold(500);
        assertAim(44.66, 2168);
        run(1010);
        assertAim(44.66, 2168);
        step();
        assertAim(0, 2168);
    }

    @Test
    public void aimsOnBlue() throws Exception {
        start(new SoloTele(Alliance.BLUE), Alliance.BLUE);
        robot.pose(new Pose(101.5, 111.5, Math.toRadians(180)));
        hold(500);
        assertAim(44.66, 2168);
    }

    @Test
    public void dualMovesTheGoal() throws Exception {
        for (Alliance alliance : Alliance.values()) {
            start(new DualTele(alliance), alliance);
            press(pad2, "right_bumper");
            robot.pose(alliance == Alliance.RED ? new Pose(40, 30, 0) : new Pose(101.5, 111.5, Math.PI));
            hold(500);
            assertAim(41.05, 2128);
            press(pad2, "left_bumper");
            hold(500);
            assertAim(44.66, 2168);
        }
    }

    @Test
    public void resetPoseOncePerPress() throws Exception {
        for (Tele tele : new Tele[]{new SoloTele(Alliance.RED), new DualTele(Alliance.RED)}) {
            start(tele, Alliance.RED);
            pad1.right_stick_button = true;
            step();
            assertPose(38.5, 70.75, 0);
            robot.pose(new Pose(40, 30, 0));
            run(100);
            assertPose(40, 30, 0);
            pad1.right_stick_button = false;
            step();
        }
    }

    @Test
    public void soloFlower() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        step();
        assertEquals(Intake.flowerUp, value("flower.setPosition"), 1e-9);
        press(pad1, "left_bumper");
        assertEquals(Intake.flowerDown, value("flower.setPosition"), 1e-9);
        press(pad1, "left_bumper");
        assertEquals(Intake.flowerUp, value("flower.setPosition"), 1e-9);
    }

    @Test
    public void dualFlower() throws Exception {
        start(new DualTele(Alliance.RED), Alliance.RED);
        press(pad2, "dpad_down");
        press(pad2, "dpad_down");
        assertEquals(Intake.flowerDown, value("flower.setPosition"), 1e-9);
        press(pad2, "dpad_up");
        assertEquals(Intake.flowerUp, value("flower.setPosition"), 1e-9);
    }

    @Test
    public void driving() throws Exception {
        start(new DualTele(Alliance.RED), Alliance.RED);
        robot.pose(new Pose(72, 72, Math.toRadians(90)));
        pad1.left_stick_y = -1;
        pad1.left_stick_x = -0.5f;
        pad1.right_stick_x = -1;
        step();
        assertDrive(1, 0.5, 0.5);
        press(pad1, "left_bumper");
        assertDrive(0.5, 0.25, 0.25);
        press(pad1, "y");
        assertDrive(0.25, -0.5, 0.25);
        press(pad1, "right_bumper");
        assertDrive(0.5, -1, 0.5);
        press(pad1, "y");
        assertDrive(1, 0.5, 0.5);
    }

    @Test
    public void blueFieldCentric() throws Exception {
        start(new SoloTele(Alliance.BLUE), Alliance.BLUE);
        press(pad1, "right_stick_button");
        press(pad1, "y");
        pad1.left_stick_y = -1;
        pad1.left_stick_x = -0.5f;
        step();
        assertDrive(1, 0.5, 0);
    }

    @Test
    public void resetPose() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        press(pad1, "right_stick_button");
        assertPose(38.5, 70.75, 0);
        start(new SoloTele(Alliance.BLUE), Alliance.BLUE);
        press(pad1, "right_stick_button");
        assertPose(103, 70.75, 180);
    }

    @Test
    public void recalibratesOncePerPress() throws Exception {
        for (Tele tele : new Tele[]{new SoloTele(Alliance.RED), new DualTele(Alliance.RED)}) {
            start(tele, Alliance.RED);
            robot.pose(new Pose(40, 30, Math.toRadians(90)));
            resets = 0;
            pad1.left_stick_y = -0.2f; // clicking the stick nudges it
            pad1.left_stick_button = true;
            run(250);
            assertEquals("waits for the robot to stop", 0, resets);
            assertDrive(0, 0, 0);
            run(1000);
            assertEquals(1, resets);
            assertEquals(0, resetPowers.forward(), 0);
            assertEquals("flywheel off", 0, resetFlywheel, 0);
            assertDrive(0.2, 0, 0);
            assertPose(40, 30, 90);
            pad1.left_stick_button = false;
            pad1.left_stick_y = 0;
            step();
        }
    }

    @Test
    public void recalibrateIgnoredWhileDrivingOrShooting() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        pad1.left_stick_y = -1;
        press(pad1, "left_stick_button");
        run(500);
        assertDrive(1, 0, 0);
        pad1.left_stick_y = 0;
        hold(100);
        press(pad1, "left_stick_button");
        run(2000);
        press(pad1, "left_stick_button");
        hold(1000);
        run(2000);
        assertEquals(0, resets);
    }

    @Test
    public void aimsFromTheNewestPose() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        hold(100);
        pending = new Pose(40, 30, Math.toRadians(90));
        hold(10);
        double turret = value("leftTurret.setServoPosition");
        hold(10);
        assertEquals(value("leftTurret.setServoPosition"), turret, 1e-9);
        assertPose(40, 30, 90);
    }

    @Test
    public void initResetKeepsStartPose() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        robot.pose(new Pose(18, 112, Math.toRadians(5)));
        pad1.x = true;
        tele.gamepad1.copy(pad1);
        tele.init_loop();
        assertPose(18, 112, 0);
    }

    @Test
    public void led() throws Exception {
        start(new SoloTele(Alliance.RED), Alliance.RED);
        step();
        assertLed(255, 0, 255);
        hold(10);
        assertLed(0, 0, 255);
        distance = 4;
        hold(10);
        assertLed(0, 255, 0);
    }
}
