package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * 위치 서보 튜너 공통 (gamepad1, 로봇은 제자리).
 * 프리셋 = 메커니즘의 static 값(예: Blocker.OPEN). B로 저장하면 그 static 값이 바로 바뀌어
 * TeleOp/Panels에도 그대로 반영된다. 끝나면 화면의 "코드에 복사" 줄을 해당 .java 기본값에 옮겨 적을 것
 * (앱을 재시작하면 사라짐).
 *
 * <pre>
 * D-pad 위/아래  위치 + / − (한 스텝)
 * RB / LB        스텝 ×10 / ÷10 (0.001 ~ 0.1)
 * D-pad 좌/우    프리셋 선택
 * A              선택한 프리셋 위치로 이동
 * B              지금 위치를 선택한 프리셋에 저장
 * X, Y, 트리거   튜너마다 추가 기능
 * </pre>
 */
public abstract class ServoTuner extends NextOpMode {

    /** 프리셋: 이름 + 메커니즘 static 값 읽기/쓰기. */
    protected static final class Preset {
        final String name;
        final DoubleSupplier get;
        final DoubleConsumer set;

        Preset(String name, DoubleSupplier get, DoubleConsumer set) {
            this.name = name;
            this.get = get;
            this.set = set;
        }
    }

    protected final KrcRobot robot;
    private final String title;
    private final String copyTarget;
    private final List<Preset> presets;

    private double position;
    private int stepExp = -2;          // 스텝 = 10^stepExp
    private int selected = 0;
    private String lastAction = "-";

    /**
     * @param title      화면 제목
     * @param copyTarget "코드에 복사" 줄에 붙일 클래스 이름 (예: "Blocker.java")
     * @param presets    첫 번째 프리셋 위치에서 시작
     */
    protected ServoTuner(KrcRobot robot, String title, String copyTarget, Preset... presets) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.title = title;
        this.copyTarget = copyTarget;
        this.presets = Arrays.asList(presets);
        robot.clearPoseSource();                           // 터렛은 정면 유지
        robot.shooter.setIdleMode(Shooter.IdleMode.OFF);   // 슈터는 꺼 둠
    }

    /** 공급받은 위치를 계속 유지하는 커맨드 (해당 메커니즘 requirement). */
    protected abstract Command holdCommand(DoubleSupplier position);

    /** 튜너별 추가 버튼 (X, Y, 트리거). */
    protected void bindExtra(CommandGamepad gp) { }

    /** 튜너별 추가 텔레메트리. */
    protected void logExtra() { }

    /** "코드에 복사" 줄 뒤에 붙일 내용. */
    protected String copyExtra() { return ""; }

    protected final double step() { return Math.pow(10, stepExp); }
    protected final double position() { return position; }
    protected final void setLastAction(String text) { lastAction = text; }

    @Override public void disabledPeriodic() {
        Telemetry.log("== " + title + " 튜너 ==");
        Telemetry.log("PLAY를 누르면 " + presets.get(0).name + " 위치로 움직입니다");
        Telemetry.log("D-pad ↑↓ 위치 / RB·LB 스텝 / D-pad ←→ 프리셋 선택 / A 이동 / B 저장");
    }

    @Override public void start() {
        position = presets.get(0).get.getAsDouble();
        holdCommand(() -> position).schedule();

        CommandGamepad gp = new CommandGamepad(gamepad1);
        gp.dpadUp().onTrue(instant(() -> move(+1)));
        gp.dpadDown().onTrue(instant(() -> move(-1)));
        gp.rightBumper().onTrue(instant(() -> stepExp = Math.min(-1, stepExp + 1)));
        gp.leftBumper().onTrue(instant(() -> stepExp = Math.max(-3, stepExp - 1)));
        gp.dpadRight().onTrue(instant(() -> selected = (selected + 1) % presets.size()));
        gp.dpadLeft().onTrue(instant(() -> selected = (selected + presets.size() - 1) % presets.size()));
        gp.a().onTrue(instant(() -> {
            Preset p = presets.get(selected);
            position = p.get.getAsDouble();
            lastAction = p.name + " 위치로 이동";
        }));
        gp.b().onTrue(instant(() -> {
            Preset p = presets.get(selected);
            p.set.accept(position);
            lastAction = String.format(Locale.US, "%s = %.3f 저장", p.name, position);
        }));
        bindExtra(gp);
    }

    private void move(int sign) {
        position = round3(Math.max(0, Math.min(1, position + sign * step())));
    }

    @Override public void periodic() {
        Telemetry.log("== " + title + " 튜너 ==");
        Telemetry.log("위치", String.format(Locale.US, "%.3f   (스텝 %s)", position, fmtStep()));
        for (int i = 0; i < presets.size(); i++) {
            Preset p = presets.get(i);
            double v = p.get.getAsDouble();
            Telemetry.log((i == selected ? "▶ " : "   ") + p.name, String.format(Locale.US, "%.3f%s",
                    v, Math.abs(v - position) < 1e-6 ? "   ← 지금 위치" : ""));
        }
        logExtra();
        Telemetry.log("마지막", lastAction);
        StringBuilder copy = new StringBuilder(copyTarget).append(":  ");
        for (Preset p : presets) copy.append(String.format(Locale.US, "%s = %.3f; ", p.name, p.get.getAsDouble()));
        Telemetry.log("코드에 복사", copy.append(copyExtra()).toString().trim());
    }

    private String fmtStep() {
        return String.format(Locale.US, "%.3f", step());
    }

    protected static double round3(double v) { return Math.round(v * 1000) / 1000.0; }
}
