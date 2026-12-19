package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

public class AimTest {
    // red robot poses: x, y, heading in degrees
    static final double[][] poses = {
            {37.5, 136, 270},
            {30, 100, 0},
            {100, 90, -120},
            {18, 112, 45},
            {55, 9, 90},
            {24, 49.5, 180},
            {105, 40, 170},
            {30, 70.25, 270}, // pivot is above 70.75, robot is not
            {30, 71.25, 90}, // robot is above 70.75, pivot is not
            {14, 92, 183}, // faces away from the goal, servo saturates at 1
            {14, 92, 179.5}, // same at 0
    };

    final Map<String, Object> devices = new HashMap<>();
    final Map<String, Double> written = new HashMap<>();
    double velocity = 0;
    final double kS = Shooter.kS, kV = Shooter.kV, kP = Shooter.kP, useRaw = Shooter.useRaw;
    Turret turret;
    Shooter shooter;

    @Before
    public void setUp() {
        HardwareMap hardwareMap = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String device) {
                return type.cast(devices.get(device));
            }
        };
        devices.put("flywheel2", device(DcMotorEx.class, "flywheel2"));
        for (String servo : new String[]{"leftTurret", "rightTurret"})
            devices.put(servo, new ServoImplEx((ServoControllerEx) device(ServoControllerEx.class, servo), 0, null));
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
    }

    @After
    public void tearDown() {
        Shooter.kS = kS;
        Shooter.kV = kV;
        Shooter.kP = kP;
        Shooter.useRaw = useRaw;
    }

    Object device(Class<?> type, String device) {
        return Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "getVelocity":
                    return velocity;
                case "setPower":
                case "setServoPosition":
                    written.put(device, (Double) args[args.length - 1]);
            }
            return null;
        });
    }

    void aim(Alliance alliance, Pose robot) {
        Pose pivot = turret.pivot(robot);
        Pose target = AimTargets.target(alliance, pivot);
        turret.face(target, robot);
        shooter.regress(target.distance(pivot));
    }

    void assertAim(String message, double[] pose) {
        double heading = Math.toRadians(pose[2]);
        double x = pose[0] - 1.26 * Math.cos(heading);
        double y = pose[1] - 1.26 * Math.sin(heading);
        double dx = 61 - x;
        double dy = (y < 70.75 ? 52 : 92) - y;

        double angle = Math.toDegrees(Math.atan2(dy, dx)) - pose[2];
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        double servo = Math.max(0, Math.min(1, 0.505 + angle / 355));

        double d = Math.hypot(dx, dy);
        int speed = (int) (-0.023914 * Math.pow(d, 3) + 3.80595 * Math.pow(d, 2) - 189.75019 * d + 5112.63422);
        speed = Math.max(2000, Math.min(2300, speed));

        assertEquals(message + " left", servo, written.get("leftTurret"), 1e-9);
        assertEquals(message + " right", 1 - servo, written.get("rightTurret"), 1e-9); // mounted reversed
        assertEquals(message + " speed", speed, shooter.target(), 0);
    }

    @Test
    public void red() {
        for (double[] p : poses) {
            aim(Alliance.RED, new Pose(p[0], p[1], Math.toRadians(p[2])));
            assertAim("red " + p[0] + ", " + p[1], p);
        }
    }

    @Test
    public void blueMirrorsRed() {
        for (double[] p : poses) {
            aim(Alliance.BLUE, new Pose(141.5 - p[0], 141.5 - p[1], Math.toRadians(p[2] + 180)));
            assertAim("blue mirror of " + p[0] + ", " + p[1], p);
        }
    }

    @Test
    public void flywheelLaw() {
        Shooter.kS = 0.05;
        Shooter.kV = 0.00034;
        Shooter.kP = 0.0025;
        Shooter.useRaw = 300;
        shooter.enable();
        shooter.target(2000);
        assertPower(0, 1);
        assertPower(1699, 1);
        assertPower(1900, 0.00034 * 2000 + 0.0025 * 100 + 0.05);
        assertPower(2050, 0.00034 * 2000 - 0.0025 * 50 + 0.05);
        assertPower(2300, 0);
        assertPower(2301, -1);
        assertPower(2600, -1);
    }

    void assertPower(double velocity, double power) {
        this.velocity = velocity;
        shooter.update();
        assertEquals("at " + velocity, power, written.get("flywheel2"), 1e-9);
    }
}
