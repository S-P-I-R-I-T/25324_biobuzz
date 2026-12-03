package org.firstinspires.ftc.teamcode.KRC.Opmodes.Auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;
import org.firstinspires.ftc.teamcode.KRC.Util.HubLed;
import org.firstinspires.ftc.teamcode.KRC.Util.PoseStore;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;

/**
 * KRC 오토 공통 루틴 (KLA BlueFinal/RedFinal과 같은 순서). 경로 좌표만 하위 클래스가 Route로 넘긴다.
 * 슈터는 오토 내내 SHOOT_RPM으로 돌고, 터렛은 Follower 위치로 셀을 추적한다.
 */
@Configurable
public abstract class KrcAuto extends NextOpMode {
    public static double SERVO_SETTLE_MS = 300;
    /** 속도 도달 후 급탄 시간. */
    public static double SHOOT_TIME_MS = 2000;
    /** 속도에 끝내 못 미쳐도 이 시간 후엔 발사 진행. */
    public static double SPINUP_TIMEOUT_MS = 2500;
    public static double INTAKE_WAIT_MS = 3000;

    /** 경로 좌표 (KLA 오토와 같은 지점들). */
    protected static final class Route {
        Pose start, shotGoIntake, flowerIntake;
        Pose goShot, goShotControl;
        Pose goIntake, goIntakeControl, flowerIntake2;
        Pose goShot2, goShot2Control;
        Pose parking;
    }

    protected final KrcRobot robot;
    private final Alliance alliance;
    private final Follower follower;
    private final Route r;

    protected KrcAuto(KrcRobot robot, Alliance alliance, Route route) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.alliance = alliance;
        this.r = route;

        follower = Constants.create(hardwareMap);
        follower.setPose(r.start);
        robot.useFollower(follower, alliance);
        robot.shooter.setIdleMode(Shooter.IdleMode.SHOOT);   // 이동 중에도 계속 예열
        HubLed.rainbow(hardwareMap);
    }

    @Override public void start() {
        sequential(
                // 0. 서보 초기 위치
                robot.flower.init(),
                waitMs(SERVO_SETTLE_MS),

                // 1. 시작 위치에서 발사
                shootHere(),

                // 2. Flower 수집
                robot.flower.open(),
                deadline(
                        sequential(
                                follow(follower, Paths.line(r.start, r.shotGoIntake).linear(r.start, r.shotGoIntake)),
                                follow(follower, Paths.line(r.shotGoIntake, r.flowerIntake).tangent()),
                                waitMs(INTAKE_WAIT_MS)),
                        robot.intakeBalls()),

                // 3. 발사 위치로 → 발사
                follow(follower, Paths.curve(r.flowerIntake, r.goShotControl, r.goShot).linear(r.flowerIntake, r.goShot)),
                hold(follower, r.goShot),
                shootHere(),

                // 4. Flower 수집 2
                deadline(
                        sequential(
                                follow(follower, Paths.curve(r.goShot, r.goIntakeControl, r.goIntake).linear(r.goShot, r.goIntake)),
                                follow(follower, Paths.line(r.goIntake, r.flowerIntake2).linear(r.goIntake, r.flowerIntake2)),
                                waitMs(INTAKE_WAIT_MS)),
                        robot.intakeBalls()),

                // 5. 발사 위치로 → 발사
                follow(follower, Paths.curve(r.flowerIntake2, r.goShot2Control, r.goShot2).linear(r.flowerIntake2, r.goShot2)),
                hold(follower, r.goShot2),
                shootHere(),
                robot.flower.close(),

                // 6. 주차
                follow(follower, Paths.line(r.goShot2, r.parking).linear(r.goShot2, r.parking))
        ).schedule();
    }

    /** 속도 도달(또는 타임아웃) 후 SHOOT_TIME_MS 동안 발사. */
    private Command shootHere() {
        return deadline(
                sequential(
                        race(waitUntil(robot.shooter::atSpeed), waitMs(SPINUP_TIMEOUT_MS)),
                        waitMs(SHOOT_TIME_MS)),
                robot.shoot());
    }

    @Override public void periodic() {
        Pose pose = follower.pose();
        PoseStore.save(pose, alliance);   // TeleOp 시작 위치로 넘김
        Telemetry.log("POSE", String.format("x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        Telemetry.log("shooter", String.format("L %.0f / R %.0f / 목표 %.0f  %s", robot.shooter.leftRpm(),
                robot.shooter.rightRpm(), robot.shooter.targetRpm(), robot.shooter.atSpeed() ? "OK" : ""));
        Telemetry.log("turret", String.format("%s  %.1f°", robot.turret.state(), robot.turret.targetDeg()));
    }

    @Override public void end() {
        HubLed.restore(hardwareMap);
    }
}
