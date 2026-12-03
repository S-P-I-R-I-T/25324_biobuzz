package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Locale;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * 슈터 속도 제어 튜닝 (gamepad1만 사용, 로봇은 제자리).
 * Shooter의 static 값(SHOOT_RPM, kV, kP, kS, kI)을 직접 바꾸므로 Panels에서도 같은 값이 보인다.
 * 끝나면 화면의 "코드에 복사" 줄을 Shooter.java 기본값에 옮겨 적을 것 (앱 재시작하면 사라짐).
 *
 * <pre>
 * A              슈터 켜기 / 끄기 (SHOOT_RPM)
 * RT 누르는 동안  실제 발사 (블로커 열림 + 속도 도달 후 급탄) → 연발 회복 확인
 * D-pad 좌/우    바꿀 값 선택 (목표RPM → kV → kP → kS → kI)
 * D-pad 위/아래  선택한 값 + / − (한 스텝)
 * RB / LB        스텝 ×10 / ÷10
 * B              kV 자동 보정 (kP=0으로 두고 속도가 안정된 뒤 누름)
 * Y              최저 RPM / 회복 시간 기록 초기화
 *
 * 순서: kP=kS=0 → A로 켜고 B를 2~3번 (kV 맞춤) → 낮은 RPM에서 모자라면 kS
 *      → kP를 올리며 RT로 연발, 회복 시간이 짧고 출렁이지 않는 값 찾기
 * </pre>
 */
@NextTeleop(name = "KRC Shooter Tuner", group = "KRC Calib")
public class ShooterTuner extends NextOpMode {

    private enum Param {
        TARGET_RPM("목표 RPM", 100, () -> Shooter.SHOOT_RPM, v -> Shooter.SHOOT_RPM = Math.max(0, v)),
        KV("kV", 0.00001, () -> Shooter.kV, v -> Shooter.kV = Math.max(0, v)),
        KP("kP", 0.0001, () -> Shooter.kP, v -> Shooter.kP = Math.max(0, v)),
        KS("kS", 0.01, () -> Shooter.kS, v -> Shooter.kS = Math.max(0, v)),
        KI("kI", 0.00001, () -> Shooter.kI, v -> Shooter.kI = Math.max(0, v));

        final String label;
        final double defaultStep;
        final DoubleSupplier get;
        final DoubleConsumer set;

        Param(String label, double defaultStep, DoubleSupplier get, DoubleConsumer set) {
            this.label = label;
            this.defaultStep = defaultStep;
            this.get = get;
            this.set = set;
        }
    }

    private final KrcRobot robot;
    private final double[] steps = new double[Param.values().length];
    private int selected = 0;

    private Command spin, shoot;
    // 연발 회복 측정
    private boolean wasAtSpeed;
    private long dropStartNs = 0;
    private double lastRecoveryMs = Double.NaN;
    private double minRpmWhileShooting = Double.NaN;
    private String lastAction = "-";

    public ShooterTuner(KrcRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        robot.clearPoseSource();                              // 터렛은 정면 유지
        robot.shooter.setIdleMode(Shooter.IdleMode.OFF);      // A로 켰을 때만 회전
        for (Param p : Param.values()) steps[p.ordinal()] = p.defaultStep;
    }

    @Override public void start() {
        CommandGamepad gp = new CommandGamepad(gamepad1);
        spin = robot.shooter.spin();
        shoot = robot.shoot();

        gp.a().toggleOnTrue(spin);
        gp.rightTrigger().isOver(0.5)
                .onTrue(instant(() -> minRpmWhileShooting = Double.NaN))
                .whileTrue(shoot);

        gp.dpadRight().onTrue(instant(() -> selected = (selected + 1) % Param.values().length));
        gp.dpadLeft().onTrue(instant(() -> selected = (selected + Param.values().length - 1) % Param.values().length));
        gp.dpadUp().onTrue(instant(() -> adjust(+1)));
        gp.dpadDown().onTrue(instant(() -> adjust(-1)));
        gp.rightBumper().onTrue(instant(() -> steps[selected] *= 10));
        gp.leftBumper().onTrue(instant(() -> steps[selected] /= 10));

        gp.b().onTrue(instant(this::calibrateKv));
        gp.y().onTrue(instant(() -> {
            lastRecoveryMs = Double.NaN;
            minRpmWhileShooting = Double.NaN;
            dropStartNs = 0;
        }));
    }

    private void adjust(int sign) {
        Param p = Param.values()[selected];
        p.set.accept(p.get.getAsDouble() + sign * steps[selected]);
        lastAction = String.format(Locale.US, "%s → %s", p.label, fmt(p.get.getAsDouble()));
    }

    /** 피드포워드만으로 목표에 닿도록: kV ← kV × 목표 / 측정. */
    private void calibrateKv() {
        double target = robot.shooter.targetRpm();
        double measured = (robot.shooter.leftRpm() + robot.shooter.rightRpm()) / 2;
        if (target <= 0 || measured < 100) {
            lastAction = "kV 보정 실패: 먼저 A로 슈터를 켜세요";
            return;
        }
        double old = Shooter.kV;
        Shooter.kV = old * target / measured;
        lastAction = String.format(Locale.US, "kV %s → %s (측정 %.0f / 목표 %.0f)%s",
                fmt(old), fmt(Shooter.kV), measured, target,
                Shooter.kP != 0 ? "  ※ kP가 0이 아니라 부정확" : "");
    }

    @Override public void periodic() {
        Shooter s = robot.shooter;
        double l = s.leftRpm(), r = s.rightRpm(), target = s.targetRpm();
        boolean atSpeed = s.atSpeed();
        long now = System.nanoTime();

        // 연발 회복: 목표 범위에서 벗어났다가 다시 들어올 때까지 걸린 시간
        if (wasAtSpeed && !atSpeed && target > 0) dropStartNs = now;
        if (!wasAtSpeed && atSpeed && dropStartNs != 0) {
            lastRecoveryMs = (now - dropStartNs) / 1e6;
            dropStartNs = 0;
        }
        wasAtSpeed = atSpeed;
        if (shoot != null && shoot.isScheduled()) {
            double low = Math.min(l, r);
            minRpmWhileShooting = Double.isNaN(minRpmWhileShooting) ? low : Math.min(minRpmWhileShooting, low);
        }

        Telemetry.log("상태", (spin != null && spin.isScheduled()) ? "회전 중"
                : (shoot != null && shoot.isScheduled()) ? "발사 중" : "정지 (A로 켜기)");
        Telemetry.log("RPM", String.format(Locale.US, "L %.0f   R %.0f   목표 %.0f   %s",
                l, r, target, atSpeed ? "OK" : ""));
        Telemetry.log("오차", String.format(Locale.US, "L %+.0f   R %+.0f   (L−R %.0f)", target - l, target - r, l - r));
        Telemetry.log("파워", String.format(Locale.US, "L %.2f   R %.2f%s", s.leftPower(), s.rightPower(),
                Math.max(Math.abs(s.leftPower()), Math.abs(s.rightPower())) >= 0.99 ? "   ⚠ 최대 파워 (목표가 너무 높음)" : ""));
        Telemetry.log("연발", String.format(Locale.US, "최저 %s rpm   회복 %s ms",
                Double.isNaN(minRpmWhileShooting) ? "-" : String.format(Locale.US, "%.0f", minRpmWhileShooting),
                Double.isNaN(lastRecoveryMs) ? "-" : String.format(Locale.US, "%.0f", lastRecoveryMs)));
        Telemetry.log("후드", String.format(Locale.US, "%.3f 고정   (Hood.POSITION, KRC Hood Tuner에서 찾기)", robot.hood.position()));
        Telemetry.log("");
        for (Param p : Param.values()) {
            boolean sel = p.ordinal() == selected;
            Telemetry.log((sel ? "▶ " : "   ") + p.label, fmt(p.get.getAsDouble())
                    + (sel ? "   (스텝 " + fmt(steps[p.ordinal()]) + ")" : ""));
        }
        Telemetry.log("마지막", lastAction);
        Telemetry.log("코드에 복사", String.format(Locale.US,
                "SHOOT_RPM = %s; kP = %s, kI = %s; kS = %s, kV = %s;",
                fmt(Shooter.SHOOT_RPM), fmt(Shooter.kP), fmt(Shooter.kI), fmt(Shooter.kS), fmt(Shooter.kV)));
    }

    private static String fmt(double v) {
        if (v == 0) return "0";
        if (Math.abs(v) >= 1) return String.format(Locale.US, "%.2f", v);
        return String.format(Locale.US, "%.3g", v);
    }
}
