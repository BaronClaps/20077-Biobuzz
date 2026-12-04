package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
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
import org.junit.Test;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.TreeMap;

// runs the real Tele loop on fake hardware; every hardware write lands in build/tele-trace.txt
public class TeleIntakeTest {
    static final Map<String, List<String>> traces = new TreeMap<>();

    static class ScriptTele extends Tele {
        final EnumSet<Button> held = EnumSet.noneOf(Button.class);

        ScriptTele() {
            super(Alliance.BLUE);
        }

        @Override
        protected void controls() {
            for (Button button : Button.values())
                bind(button, () -> held.contains(button));
        }
    }

    final Map<String, Object> last = new HashMap<>();
    final List<String> trace = new ArrayList<>();
    boolean beamBlocked = false, transferOver = false;
    long loops = 0;
    double telemetryMs;
    ScriptTele tele;
    String name;

    @Before
    public void setUp() throws Exception {
        Timer.now = 0;
        telemetryMs = Tele.telemetryMs;
        Tele.telemetryMs = Double.MAX_VALUE;

        Map<String, Object> devices = new HashMap<>();
        HardwareMap hardwareMap = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String device) {
                return type.cast(devices.get(device));
            }
        };
        for (String motor : new String[]{"intake", "transfer", "shooterBottom"})
            devices.put(motor, device(DcMotorEx.class, motor));
        for (String servo : new String[]{"gate", "flowerLeft", "flowerRight", "adjLeft", "adjRight", "hood"})
            devices.put(servo, device(Servo.class, servo));
        devices.put("beam", device(DigitalChannel.class, "beam"));
        devices.put("hive", new AnalogInput((AnalogInputController) device(AnalogInputController.class, "hive"), 0));
        devices.put("turretLeft", new ServoImplEx((ServoControllerEx) device(ServoControllerEx.class, "turretLeft"), 0, null));
        devices.put("turretRight", new ServoImplEx((ServoControllerEx) device(ServoControllerEx.class, "turretRight"), 0, null));

        Localizer localizer = new Localizer() {
            MotionState state = MotionState.zero();

            public void setPose(Pose pose) {
                state = state.withPose(pose);
            }

            public MotionState state() {
                return state;
            }

            public void update() {
            }

            public void reset() {
            }
        };

        Drivetrain drivetrain = new Drivetrain() {
            public void drive(DrivePowers powers, boolean brake) {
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
        Robot robot = (Robot) unsafe.getClass().getMethod("allocateInstance", Class.class).invoke(unsafe, Robot.class);
        set(Robot.class, robot, "alliance", Alliance.BLUE);
        set(Robot.class, robot, "intake", new Intake(hardwareMap));
        set(Robot.class, robot, "shooter", new Shooter(hardwareMap));
        set(Robot.class, robot, "turret", new Turret(hardwareMap));
        set(Robot.class, robot, "follower", new Follower(localizer, drivetrain, new Foresight(Constants.foresightConfig)));
        set(Robot.class, robot, "light", new Light(hardwareMap));
        set(Robot.class, robot, "driveMotors", new LinkedHashMap<>());
        set(Robot.class, robot, "hubs", Collections.emptyList());
        set(Robot.class, robot, "loop", new Timer());

        tele = new ScriptTele();
        set(Tele.class, tele, "robot", robot);
        tele.controls();
        tele.start();
    }

    @After
    public void tearDown() {
        Tele.telemetryMs = telemetryMs;
        if (name != null)
            traces.put(name, trace);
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
                case "isOverCurrent":
                    return device.equals("transfer") && transferOver;
                case "getState":
                    return !beamBlocked;
                case "hashCode":
                    return System.identityHashCode(proxy);
                case "equals":
                    return proxy == args[0];
                case "toString":
                case "getDeviceName":
                    return device;
            }
            if (method.getReturnType() == void.class && args != null && method.getName().startsWith("set"))
                record(device + "." + method.getName(), args.length == 1 ? args[0] : java.util.Arrays.toString(args));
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
        Timer.now += 10_000_000L;
        loops++;
        tele.loop();
    }

    void run(int ms) {
        for (int i = 0; i < ms / 10; i++)
            step();
    }

    void press(Tele.Button button) {
        tele.held.add(button);
        step();
        tele.held.remove(button);
    }

    double power(String motor) {
        return (double) last.getOrDefault(motor + ".setPower", 0.0);
    }

    void assertIntake(double intake, double transfer) {
        assertEquals("intake power", intake, power("intake"), 1e-9);
        assertEquals("transfer power", transfer, power("transfer"), 1e-9);
    }

    void stepUntilIntaking() {
        for (int i = 0; i < 300 && power("intake") != Intake.inIntakePower; i++)
            step();
    }

    @Test
    public void inThenPassive() {
        name = "inThenPassive";
        press(Tele.Button.IN);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
        run(300);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
        beamBlocked = true;
        run(500);
        assertIntake(Intake.passiveIntakePower, Intake.passiveTransferPower);
    }

    @Test
    public void inSemiThenPassive() {
        name = "inSemiThenPassive";
        press(Tele.Button.IN);
        run(100);
        transferOver = true;
        run(500);
        assertIntake(Intake.inIntakePower, 0);
        transferOver = false;
        beamBlocked = true;
        run(500);
        assertIntake(Intake.passiveIntakePower, Intake.passiveTransferPower);
    }

    @Test
    public void blipsStayIn() {
        name = "blipsStayIn";
        press(Tele.Button.IN);
        run(300);
        for (int i = 0; i < 20; i++) {
            transferOver = true;
            step();
            transferOver = false;
            beamBlocked = true;
            step();
            beamBlocked = false;
            run(100);
        }
        run(500);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }

    @Test
    public void shootCycle() {
        name = "shootCycle";
        press(Tele.Button.IN);
        beamBlocked = true;
        run(500);
        assertIntake(Intake.passiveIntakePower, Intake.passiveTransferPower);
        beamBlocked = false;
        press(Tele.Button.SHOOT);
        assertEquals(Intake.gateOpen, (double) last.get("gate.setPosition"), 1e-9);
        assertIntake(0, 0);
        run(100);
        assertIntake(0, 0);
        run(200);
        assertIntake(Intake.shootIntakePower, Intake.shootTransferPower);
        run(1300);
        assertIntake(Intake.shootIntakePower, Intake.shootTransferPower);
        run(200);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
        assertEquals(Intake.gateClosed, (double) last.get("gate.setPosition"), 1e-9);
        run(1000);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }

    @Test
    public void toggles() {
        name = "toggles";
        press(Tele.Button.IN);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
        press(Tele.Button.IN);
        assertIntake(0, 0);
        press(Tele.Button.OUT);
        assertIntake(Intake.outIntakePower, Intake.outTransferPower);
        press(Tele.Button.OUT);
        assertIntake(0, 0);
        press(Tele.Button.OUT);
        press(Tele.Button.IN);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
        transferOver = true;
        run(500);
        assertIntake(Intake.inIntakePower, 0);
        press(Tele.Button.IN);
        assertIntake(0, 0);
        transferOver = false;
        press(Tele.Button.IN);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }

    @Test
    public void ignoresIntakeButtonsWhileTransferring() {
        name = "ignoresIntakeButtonsWhileTransferring";
        press(Tele.Button.SHOOT);
        run(500);
        assertIntake(Intake.shootIntakePower, Intake.shootTransferPower);
        press(Tele.Button.IN);
        press(Tele.Button.OUT);
        assertIntake(Intake.shootIntakePower, Intake.shootTransferPower);
        run(1500);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }

    @Test
    public void semiNeedsTwoReadingsAfterShot() {
        name = "semiNeedsTwoReadingsAfterShot";
        press(Tele.Button.IN);
        transferOver = true;
        run(500);
        assertIntake(Intake.inIntakePower, 0);
        press(Tele.Button.SHOOT);
        stepUntilIntaking();
        transferOver = false;
        run(1000);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }

    @Test
    public void passiveNeedsTwoReadingsAfterShot() {
        name = "passiveNeedsTwoReadingsAfterShot";
        press(Tele.Button.IN);
        beamBlocked = true;
        run(500);
        assertIntake(Intake.passiveIntakePower, Intake.passiveTransferPower);
        press(Tele.Button.SHOOT);
        stepUntilIntaking();
        beamBlocked = false;
        run(1000);
        assertIntake(Intake.inIntakePower, Intake.inTransferPower);
    }
}
