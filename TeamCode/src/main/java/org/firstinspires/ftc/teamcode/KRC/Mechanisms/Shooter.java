package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

/**
 * 발사 모터 shooterL / shooterR.
 * 두 모터는 반대 방향(shooterR REVERSE)으로 돌고, 같은 RPM 목표를 각각의 속도 PID+FF로 따라간다.
 * → 한 축에 물려 있으면 같은 엔코더 값을 보고 같은 출력을 내서 서로 싸우지 않고,
 *   따로 된 휠이어도 각자 같은 속도로 맞춰진다.
 *
 * 기본 커맨드: idleMode에 따라 0 / IDLE_RPM / SHOOT_RPM 유지 (TeleOp 예열, 오토 상시 회전).
 */
@Configurable
public class Shooter implements Mechanism {
    /** 모터 엔코더 CPR (goBILDA 6000rpm 1:1 = 28). */
    public static double TICKS_PER_REV = 28;

    /** 출력 = kP*오차(rpm) + kS*sign + kV*목표(rpm). kV는 12V 기준이며 배터리 전압으로 보정. */
    public static double kP = 0.0006, kI = 0, kD = 0;
    public static double kS = 0.0, kV = 0.00026;
    public static boolean VOLTAGE_COMPENSATION = true;

    public static double SHOOT_RPM = 2800;
    public static double IDLE_RPM = 1700;
    public static double TOLERANCE_RPM = 100;

    public enum IdleMode { OFF, IDLE, SHOOT }

    private final NextMotor left = new NextMotor("shooterL", Degrees.of(360.0 / TICKS_PER_REV));
    private final NextMotor right = new NextMotor("shooterR", Degrees.of(360.0 / TICKS_PER_REV));

    private IdleMode idleMode = IdleMode.OFF;
    private double targetRpm = 0;
    private double leftRpm, rightRpm;
    private double appliedTicksPerRev = TICKS_PER_REV;
    private double voltage = 12;
    private long nextVoltageReadNs = 0;

    public Shooter() {
        left.setDirection(NextMotor.Direction.FORWARD);
        right.setDirection(NextMotor.Direction.REVERSE);
        left.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        right.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override public Command getDefaultCommand() {
        return infinite(() -> setTarget(idleRpm()));
    }

    @Override public void periodic() {
        if (TICKS_PER_REV != appliedTicksPerRev) {
            left.setAnglePerCount(Degrees.of(360.0 / TICKS_PER_REV));
            right.setAnglePerCount(Degrees.of(360.0 / TICKS_PER_REV));
            appliedTicksPerRev = TICKS_PER_REV;
        }
        applyGains(left);
        applyGains(right);
        leftRpm = left.getEncoderVelocity().into(RotationsPerMinute);
        rightRpm = right.getEncoderVelocity().into(RotationsPerMinute);
    }

    private void applyGains(NextMotor m) {
        long now = System.nanoTime();
        if (VOLTAGE_COMPENSATION && now >= nextVoltageReadNs) {
            double v = RobotController.getInputVoltage().getMagnitude();
            if (v > 6) voltage = v;
            nextVoltageReadNs = now + 500_000_000L;
        }
        double comp = VOLTAGE_COMPENSATION ? 12.0 / voltage : 1.0;
        m.getVelocityConstants().setKP(kP);
        m.getVelocityConstants().setKI(kI);
        m.getVelocityConstants().setKD(kD);
        m.getVelocityConstants().setKS(kS * comp);
        m.getVelocityConstants().setKV(kV * comp);
    }

    private void setTarget(double rpm) {
        targetRpm = rpm;
        if (rpm <= 0) {
            // 0이면 PID로 잡지 않고 그냥 놓아서 관성으로 멈추게
            left.setThrottle(0);
            right.setThrottle(0);
        } else {
            left.setVelocitySetpoint(RotationsPerMinute.of(rpm));
            right.setVelocitySetpoint(RotationsPerMinute.of(rpm));
        }
    }

    private double idleRpm() {
        switch (idleMode) {
            case IDLE: return IDLE_RPM;
            case SHOOT: return SHOOT_RPM;
            default: return 0;
        }
    }

    /** 실행되는 동안 SHOOT_RPM 유지. 끝나면 기본 커맨드(예열)로 돌아간다. */
    public Command spin() { return infinite(() -> setTarget(SHOOT_RPM)); }

    public void setIdleMode(IdleMode mode) { idleMode = mode; }

    /** 두 모터 모두 목표 RPM ± TOLERANCE_RPM 안. */
    public boolean atSpeed() {
        return targetRpm > 0
                && Math.abs(leftRpm - targetRpm) <= TOLERANCE_RPM
                && Math.abs(rightRpm - targetRpm) <= TOLERANCE_RPM;
    }

    public double targetRpm() { return targetRpm; }
    public double leftRpm() { return leftRpm; }
    public double rightRpm() { return rightRpm; }
    /** 지금 모터에 들어가는 파워(-1~1). 1에 붙어 있으면 목표가 너무 높아 못 따라감. */
    public double leftPower() { return left.getThrottle(); }
    public double rightPower() { return right.getThrottle(); }
}
