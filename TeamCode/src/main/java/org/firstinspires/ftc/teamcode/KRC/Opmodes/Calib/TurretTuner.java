package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Turret;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Locale;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * 터렛 튜너 (gamepad1, 로봇은 제자리). 배선이 당기지 않는지 보면서 천천히.
 *
 * <pre>
 * Y              모드 전환: [서보 위치] ↔ [터렛 각도]
 *
 * [서보 위치] 모드 — SERVO_CENTER 찾기
 *   D-pad 위/아래  서보 위치 + / −
 *   RB / LB        스텝 ×10 / ÷10 (0.001 ~ 0.1)
 *   A              SERVO_CENTER 위치로
 *   B              지금 위치를 SERVO_CENTER로 저장 (터렛이 로봇 정면을 볼 때)
 *
 * [터렛 각도] 모드 — 방향/기어비 확인
 *   D-pad 위/아래  각도 + / − (+ = 반시계)
 *   RB / LB        각도 스텝 (1 / 5 / 15 / 45 / 90°)
 *   A              0°(정면)로
 *   X              SERVO_REVERSED 토글 (+각도인데 시계로 돌면)
 *   D-pad 좌/우    SERVO_RANGE_DEG − / + 1° (명령한 만큼 안 돌면: 덜 돌면 −, 더 돌면 +)
 * </pre>
 * 조준 미세 보정(AIM_OFFSET_DEG)은 위치 정보가 필요하므로 TeleOp 중에 Panels에서 조정.
 */
@NextTeleop(name = "KRC Turret Tuner", group = "KRC Calib")
public class TurretTuner extends NextOpMode {
    private static final double[] ANGLE_STEPS = {1, 5, 15, 45, 90};

    private enum Mode { SERVO, ANGLE }

    private final KrcRobot robot;
    private Mode mode = Mode.SERVO;
    private double servoPos;
    private int servoStepExp = -2;     // 스텝 = 10^exp
    private double angleDeg = 0;
    private int angleStepIdx = 2;      // 15°
    private Command servoCmd, angleCmd;
    private String lastAction = "-";

    public TurretTuner(KrcRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        robot.clearPoseSource();
        robot.shooter.setIdleMode(Shooter.IdleMode.OFF);
    }

    @Override public void disabledPeriodic() {
        Telemetry.log("== 터렛 튜너 ==");
        Telemetry.log("PLAY를 누르면 SERVO_CENTER(" + String.format(Locale.US, "%.3f", Turret.SERVO_CENTER) + ")로 움직입니다");
        Telemetry.log("Y 모드 전환 / D-pad ↑↓ 이동 / RB·LB 스텝 / A 정면 / B 저장 / X 방향 반전");
    }

    @Override public void start() {
        servoPos = Turret.SERVO_CENTER;
        servoCmd = robot.turret.holdServoPosition(() -> servoPos);
        angleCmd = robot.turret.holdAngle(() -> angleDeg);
        servoCmd.schedule();

        CommandGamepad gp = new CommandGamepad(gamepad1);
        gp.y().onTrue(instant(this::toggleMode));
        gp.dpadUp().onTrue(instant(() -> nudge(+1)));
        gp.dpadDown().onTrue(instant(() -> nudge(-1)));
        gp.rightBumper().onTrue(instant(() -> changeStep(+1)));
        gp.leftBumper().onTrue(instant(() -> changeStep(-1)));
        gp.a().onTrue(instant(this::goCenter));
        gp.b().onTrue(instant(this::saveCenter));
        gp.x().onTrue(instant(() -> {
            Turret.SERVO_REVERSED = !Turret.SERVO_REVERSED;
            lastAction = "SERVO_REVERSED = " + Turret.SERVO_REVERSED;
        }));
        gp.dpadRight().onTrue(instant(() -> adjustRange(+1)));
        gp.dpadLeft().onTrue(instant(() -> adjustRange(-1)));
    }

    private void toggleMode() {
        if (mode == Mode.SERVO) {
            mode = Mode.ANGLE;
            angleDeg = 0;                                   // 각도 모드는 정면에서 시작
            angleCmd.schedule();                            // 같은 메커니즘 → servoCmd를 덮어씀
            lastAction = "터렛 각도 모드 (0°에서 시작)";
        } else {
            mode = Mode.SERVO;
            servoPos = round3(robot.turret.servoPosition()); // 지금 자리에서 이어서 (점프 없음)
            servoCmd.schedule();
            lastAction = "서보 위치 모드";
        }
    }

    private void nudge(int sign) {
        if (mode == Mode.SERVO) {
            servoPos = round3(Math.max(0, Math.min(1, servoPos + sign * Math.pow(10, servoStepExp))));
        } else {
            double limit = Turret.MAX_TURRET_DEG;
            angleDeg = Math.max(-limit, Math.min(limit, angleDeg + sign * ANGLE_STEPS[angleStepIdx]));
        }
    }

    private void changeStep(int dir) {
        if (mode == Mode.SERVO) servoStepExp = Math.max(-3, Math.min(-1, servoStepExp + dir));
        else angleStepIdx = Math.max(0, Math.min(ANGLE_STEPS.length - 1, angleStepIdx + dir));
    }

    private void goCenter() {
        if (mode == Mode.SERVO) servoPos = Turret.SERVO_CENTER;
        else angleDeg = 0;
        lastAction = "정면으로";
    }

    private void saveCenter() {
        if (mode != Mode.SERVO) {
            lastAction = "B 저장은 서보 위치 모드에서만 (Y로 전환)";
            return;
        }
        Turret.SERVO_CENTER = servoPos;
        lastAction = String.format(Locale.US, "SERVO_CENTER = %.3f 저장", servoPos);
    }

    private void adjustRange(int sign) {
        if (mode != Mode.ANGLE) {
            lastAction = "SERVO_RANGE_DEG 조정은 터렛 각도 모드에서만 (Y로 전환)";
            return;
        }
        Turret.SERVO_RANGE_DEG = Math.max(90, Turret.SERVO_RANGE_DEG + sign);
        lastAction = String.format(Locale.US, "SERVO_RANGE_DEG = %.0f", Turret.SERVO_RANGE_DEG);
    }

    @Override public void periodic() {
        Telemetry.log("== 터렛 튜너 ==");
        if (mode == Mode.SERVO) {
            Telemetry.log("모드", "서보 위치  (Y: 각도 모드)");
            Telemetry.log("서보", String.format(Locale.US, "%.3f   (스텝 %.3f)", servoPos, Math.pow(10, servoStepExp)));
            Telemetry.log("할 일", "터렛이 로봇 정면을 보게 맞춘 뒤 B → SERVO_CENTER 저장");
        } else {
            double actual = robot.turret.targetDeg();
            Telemetry.log("모드", "터렛 각도  (Y: 서보 모드)");
            Telemetry.log("각도", String.format(Locale.US, "명령 %+.0f°  (스텝 %.0f°)%s", angleDeg,
                    ANGLE_STEPS[angleStepIdx], Math.abs(actual - angleDeg) > 0.01
                            ? String.format(Locale.US, "  → 리밋으로 %+.1f°", actual) : ""));
            Telemetry.log("서보", String.format(Locale.US, "%.3f", robot.turret.servoPosition()));
            Telemetry.log("확인 1", "+각도 → 위에서 볼 때 반시계로 돌아야 함 (시계면 X)");
            Telemetry.log("확인 2", "90° 명령 → 실제 90°? 덜 돌면 D-pad ←, 더 돌면 D-pad →");
        }
        Telemetry.log("");
        Telemetry.log("SERVO_CENTER", String.format(Locale.US, "%.3f", Turret.SERVO_CENTER));
        Telemetry.log("SERVO_REVERSED", String.valueOf(Turret.SERVO_REVERSED));
        Telemetry.log("SERVO_RANGE_DEG", String.format(Locale.US, "%.0f°  → 터렛 총 %.0f° (기어비 ×%.2f)",
                Turret.SERVO_RANGE_DEG, Turret.turretTravelDeg(), Turret.gearRatio()));
        Telemetry.log("MAX_TURRET_DEG", String.format(Locale.US, "±%.0f°  (배선이 당기면 Panels에서 줄이기)",
                Turret.MAX_TURRET_DEG));
        Telemetry.log("마지막", lastAction);
        Telemetry.log("코드에 복사", String.format(Locale.US,
                "Turret.java:  SERVO_CENTER = %.3f; SERVO_REVERSED = %b; SERVO_RANGE_DEG = %.0f;",
                Turret.SERVO_CENTER, Turret.SERVO_REVERSED, Turret.SERVO_RANGE_DEG));
    }

    private static double round3(double v) { return Math.round(v * 1000) / 1000.0; }
}
