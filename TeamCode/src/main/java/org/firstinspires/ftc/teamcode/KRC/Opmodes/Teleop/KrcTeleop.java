package org.firstinspires.ftc.teamcode.KRC.Opmodes.Teleop;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;
import org.firstinspires.ftc.teamcode.KRC.Util.HubLed;
import org.firstinspires.ftc.teamcode.KRC.Util.PoseStore;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * KRC TeleOp 공통. 진영과 리셋 위치만 하위 클래스에서 정한다.
 *
 * <pre>
 * gamepad1 (드라이버)
 *   왼쪽 스틱     이동(필드 기준)
 *   오른쪽 스틱   기울인 방향으로 헤딩 스냅
 *   D-pad 좌/우   제자리 회전
 *   LT / RT / 둘다 느리게 / 더 느리게 / 더 더 느리게
 *   L3            지금 방향을 "앞"으로
 *   OPTIONS/SHARE 로컬라이저 위치 리셋 (gamepad2도 동일)
 *
 * gamepad2 (오퍼레이터)
 *   A 누르는 동안  흡입 (블로커 닫힘)
 *   B 누르는 동안  역방향
 *   RT 누르는 동안 발사 (블로커 열림, 속도 도달 후 급탄)
 *   D-pad 위/아래  flower 열기/닫기
 *   Y             터렛 추적 끄기(정면 고정) / 다시 켜기
 * </pre>
 */
public abstract class KrcTeleop extends NextOpMode {
    private final KrcRobot robot;
    private final Alliance alliance;
    private final boolean startedFromAuto;
    private boolean wasReady;

    /** OPTIONS 위치 (= 시작 위치). */
    protected abstract Pose optionsPose();
    /** SHARE 위치. */
    protected abstract Pose sharePose();

    protected KrcTeleop(KrcRobot robot, Alliance alliance) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.alliance = alliance;

        // INIT: 로컬라이저 생성, 오토 위치 이어받기
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Pose fromAuto = PoseStore.take(alliance);
        startedFromAuto = fromAuto != null;
        localizer.setPose(startedFromAuto ? fromAuto : optionsPose());
        robot.useLocalizer(localizer, alliance);
        robot.shooter.setIdleMode(Shooter.IdleMode.IDLE);   // 상시 예열
        robot.drivetrain.setDriverForward(optionsPose().heading());
        HubLed.rainbow(hardwareMap);
    }

    @Override public void start() {
        robot.flower.init().schedule();
        robot.drivetrain.fieldCentric(gamepad1, () -> robot.pose().heading()).schedule();

        CommandGamepad driver = new CommandGamepad(gamepad1);
        CommandGamepad operator = new CommandGamepad(gamepad2);

        // ── 드라이버 ──
        // 이동/회전/감속(LT·RT)은 fieldCentric 커맨드가 gamepad1에서 직접 읽는다
        driver.leftStickButton().onTrue(instant(() -> robot.drivetrain.setDriverForward(robot.pose().heading())));

        // ── 오퍼레이터 ──
        operator.a().whileTrue(robot.intakeBalls());
        operator.b().whileTrue(robot.intake.outtake());
        operator.rightTrigger().isOver(0.5).whileTrue(robot.shoot());
        operator.dpadUp().onTrue(robot.flower.open());
        operator.dpadDown().onTrue(robot.flower.close());
        operator.y().toggleOnTrue(robot.turret.holdCenter());

        // ── 위치 리셋: 로봇을 해당 모서리에 두고 OPTIONS / SHARE ──
        for (CommandGamepad pad : new CommandGamepad[]{driver, operator}) {
            pad.start().onTrue(instant(() -> robot.setPose(optionsPose())));
            pad.back().onTrue(instant(() -> robot.setPose(sharePose())));
        }
    }

    @Override public void periodic() {
        boolean ready = robot.readyToShoot();
        if (ready && !wasReady) gamepad2.rumble(200);
        wasReady = ready;
        HubLed.showReady(hardwareMap, ready);

        Pose pose = robot.pose();
        if (pose != null) {
            Telemetry.log("POSE", String.format("x %.1f  y %.1f  h %.1f°  (%s)", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()), startedFromAuto ? "오토에서 이어받음" : "OPTIONS 위치 시작"));
            Telemetry.log("target", String.format("%s  %.1f in", robot.turret.targetName(), alliance.distanceToTarget(pose)));
        }
        Telemetry.log("READY", ready ? "■■■ 발사 가능 ■■■" : "-");
        Telemetry.log("shooter", String.format("L %.0f / R %.0f / 목표 %.0f rpm  %s",
                robot.shooter.leftRpm(), robot.shooter.rightRpm(), robot.shooter.targetRpm(),
                robot.shooter.atSpeed() ? "OK" : "spin-up"));
        Telemetry.log("turret", String.format("%s  %.1f°  servo %.3f",
                robot.turret.state(), robot.turret.targetDeg(), robot.turret.servoPosition()));
        Telemetry.log("intake", String.format("%.2f   flower %.3f   hood %.3f   speed %.2f",
                robot.intake.power(), robot.flower.position(), robot.hood.position(), robot.drivetrain.speed()));
    }

    @Override public void end() {
        HubLed.restore(hardwareMap);
    }
}
