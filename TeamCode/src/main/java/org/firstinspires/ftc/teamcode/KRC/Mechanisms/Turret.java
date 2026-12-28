package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;
import org.firstinspires.ftc.teamcode.KRC.Util.Field;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/**
 * turret 서보 (Axon MAX MK2, 위치 모드).
 *
 * <pre>
 * 기어: 서보 48T → 15T  (×48/15 = 3.2 빨라짐, 방향 반전)
 *       15T와 같은 축의 90T → 터렛 150T  (×90/150 = 0.6, 방향 다시 반전)
 *       ⇒ 터렛 각도 = 서보 각도 × 1.92, 회전 방향은 서보와 같음
 *       ⇒ 서보 355° 전체 = 터렛 약 682° (±341°)
 * </pre>
 *
 * 0° = 로봇 정면, + = 반시계 (Pedro heading과 같은 방향).
 * 서보에는 엔코더가 없으므로 SERVO_CENTER(=터렛 정면일 때 서보 위치)를 조립 후 맞춰야 한다.
 *
 * 기본 커맨드 = 진영 셀 자동 추적. 단 중앙 타일 구역(Field.inMidZone)에서는 목표가 두 셀 사이에서
 * 계속 바뀌어 흔들리므로 추적을 멈추고 마지막 각도를 유지한다.
 */
@Configurable
public class Turret implements Mechanism {
    // ── 기어/서보 ──
    public static double SERVO_RANGE_DEG = 355;           // Axon MAX MK2 (PWM 500~2500us) 전체 회전각
    public static double PWM_MIN_US = 500, PWM_MAX_US = 2500;
    public static double SERVO_GEAR = 48, IDLER_GEAR = 15;
    public static double DRIVE_GEAR = 90, TURRET_GEAR = 150;
    /** 터렛이 로봇 정면을 볼 때의 서보 위치. */
    public static double SERVO_CENTER = 0.5;
    /**
     * 서보 위치가 커질 때 터렛이 시계 방향으로 돌면 true.
     * 각도 → 서보 위치 계산의 부호만 뒤집는다 (SERVO_CENTER 값은 그대로 유효).
     */
    public static boolean SERVO_REVERSED = false;

    // ── 제한/조준 ──
    /** 소프트 리밋(±°). 서보는 ±341°까지 돌릴 수 있어 배선을 지켜 주는 것은 이 값뿐이다. */
    public static double MAX_TURRET_DEG = 200;
    /** 조준 미세 보정(°). 계속 한쪽으로 빗나가면 조정. */
    public static double AIM_OFFSET_DEG = 0;

    public enum State { TRACKING, MID_ZONE_HOLD, NO_POSE, MANUAL }

    private final NextServo servo = new NextServo("turret", 0.0005, NextMotor.Direction.FORWARD);

    private Supplier<Pose> poseSupplier = () -> null;
    private Alliance alliance = null;
    private double targetDeg = 0;
    private State state = State.NO_POSE;
    private Pose lastTarget;
    /** 튜너에서 서보 위치를 직접 지정할 때만 사용 (null = 각도로 계산). */
    private Double rawServoPosition = null;

    public Turret() {
        servo.setPwmRange(PWM_MIN_US, PWM_MAX_US);
    }

    /** 터렛 각도 / 서보 각도 = (48/15) × (90/150) = 1.92 */
    public static double gearRatio() { return (SERVO_GEAR / IDLER_GEAR) * (DRIVE_GEAR / TURRET_GEAR); }

    /** 서보 0→1 동안 터렛이 도는 총 각도(°). */
    public static double turretTravelDeg() { return SERVO_RANGE_DEG * gearRatio(); }

    @Override public Command getDefaultCommand() { return track(); }

    @Override public void periodic() {
        targetDeg = clamp(targetDeg);
        double pos = rawServoPosition != null
                ? rawServoPosition
                : SERVO_CENTER + (SERVO_REVERSED ? -1 : 1) * targetDeg / turretTravelDeg();
        servo.setPosition(Math.max(0, Math.min(1, pos)));
    }

    /** 위치/진영 공급원. OpMode가 시작할 때 설정. */
    public void setSources(Supplier<Pose> poseSupplier, Alliance alliance) {
        this.poseSupplier = poseSupplier;
        this.alliance = alliance;
        this.lastTarget = null;
    }

    /** 진영 셀 자동 추적 (기본 커맨드). */
    public Command track() { return infinite(this::updateTracking); }

    /** 실행되는 동안 정면(0°) 고정. toggleOnTrue로 묶으면 추적 끄기/켜기. */
    public Command holdCenter() { return holdAngle(0); }

    public Command holdAngle(double deg) { return holdAngle(() -> deg); }

    /** 실행되는 동안 공급받은 터렛 각도(°) 유지. 리밋은 periodic에서 적용. */
    public Command holdAngle(DoubleSupplier deg) {
        return infinite(() -> {
            state = State.MANUAL;
            targetDeg = deg.getAsDouble();
        });
    }

    /** 튜너 전용: 각도 계산 없이 서보 위치(0~1)를 직접 유지. SERVO_CENTER 찾을 때 사용. */
    public Command holdServoPosition(DoubleSupplier position) {
        return infinite(() -> {
                    state = State.MANUAL;
                    rawServoPosition = position.getAsDouble();
                })
                .setEnd(end -> rawServoPosition = null);
    }

    private void updateTracking() {
        Pose pose = poseSupplier.get();
        if (pose == null || alliance == null) {
            state = State.NO_POSE;          // 마지막 각도 유지
            return;
        }
        if (Field.inMidZone(pose)) {
            state = State.MID_ZONE_HOLD;    // 중앙 타일: 목표가 왔다 갔다 하므로 추적 중지, 각도 유지
            return;
        }
        state = State.TRACKING;
        lastTarget = alliance.targetFor(pose);
        double aim = Math.toDegrees(Math.atan2(lastTarget.y() - pose.y(), lastTarget.x() - pose.x()) - pose.heading())
                + AIM_OFFSET_DEG;
        targetDeg = closestReachable(aim, targetDeg);
    }

    /** ±360° 후보 중 리밋 안에서 지금 각도와 가장 가까운 것 (뒤로 넘어갈 때 한 바퀴 도는 것 방지). */
    private static double closestReachable(double aimDeg, double currentDeg) {
        aimDeg = Math.IEEEremainder(aimDeg, 360);
        Double best = null;
        for (int k = -1; k <= 1; k++) {
            double c = aimDeg + k * 360;
            if (Math.abs(c) <= MAX_TURRET_DEG && (best == null || Math.abs(c - currentDeg) < Math.abs(best - currentDeg))) {
                best = c;
            }
        }
        return best != null ? best : clamp(aimDeg);
    }

    private static double clamp(double deg) {
        double limit = Math.min(MAX_TURRET_DEG, turretTravelDeg() / 2);
        return Math.max(-limit, Math.min(limit, deg));
    }

    public State state() { return state; }
    public boolean isTracking() { return state == State.TRACKING; }
    public double targetDeg() { return targetDeg; }
    public double servoPosition() { return servo.getPosition(); }
    public String targetName() {
        if (lastTarget == null || alliance == null) return "-";
        return lastTarget == alliance.garden() ? "Garden" : "Flower";
    }
}
