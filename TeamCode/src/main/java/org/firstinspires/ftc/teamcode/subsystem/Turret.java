package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import static com.pedropathing.utils.Angle.normalizeSigned;

@Config
public class Turret {
    private final ServoImplEx left, right;
    private double pwm = 1000;
    private static final double ppr = (-1500+1000) / (Math.PI/2 );
    public static final double center = 1000;

    // forward is +, left is +
    public static double pivotForward = -0.59, pivotLeft = 0;

    public Turret(HardwareMap hardwareMap) {
        left = hardwareMap.get(ServoImplEx.class, "turretLeft");
        right = hardwareMap.get(ServoImplEx.class, "turretRight");

        left.setPwmRange(new PwmControl.PwmRange(500,2500));
        right.setPwmRange(new PwmControl.PwmRange(500,2500));

        left.setPwmEnable();
        right.setPwmEnable();
    }

    public void pwm(double pwm) {
        pwm = Math.max(511, Math.min(2489, pwm)); // stay off the servo's encoder seam at 500/2500
        this.pwm = pwm;
        left.setPulseWidth(pwm);
        right.setPulseWidth(pwm);
    }

    public double pwm() {
        return pwm;
    }

    public void manual(double increment) {
        pwm(pwm() + increment);
    }

    public double angle() {
        return normalizeSigned((pwm() - center) / ppr);
    }

    public void angle(double radians) {
        radians = Math.max(Math.toRadians(-268), Math.min(Math.toRadians(88), radians));
        pwm(center + ppr * radians);
    }

    public void face(Pose targetPose, Pose robotPose) {
        angle(returnFace(targetPose, robotPose));
    }

    public double returnFace(Pose targetPose, Pose robotPose) {
        double heading = robotPose.heading();
        double pivotX = robotPose.x() + pivotForward * Math.cos(heading) - pivotLeft * Math.sin(heading);
        double pivotY = robotPose.y() + pivotForward * Math.sin(heading) + pivotLeft * Math.cos(heading);
        double angleToTargetFromCenter = Math.atan2(targetPose.y() - pivotY, targetPose.x() - pivotX);
        double desired = normalizeSigned(angleToTargetFromCenter - robotPose.heading());

        if (desired > Math.PI / 2) desired -= 2 * Math.PI;

        return desired;
    }
}
