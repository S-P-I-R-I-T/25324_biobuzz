package org.firstinspires.ftc.teamcode.KRC.Robot;

import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Blocker;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Flower;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Hood;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Turret;
import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;

import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

/**
 * KRC 로봇. NextFTC가 자동으로 찾아서 하나만 만들고 @NextTeleop / @NextAutonomous OpMode 생성자에 넣어 준다.
 * 메커니즘 periodic / 기본 커맨드 / 모터 제어 루프는 NextFTC 훅이 알아서 돌린다.
 */
public class KrcRobot implements NextRobot {
    public final Drivetrain drivetrain = new Drivetrain();
    public final Shooter shooter = new Shooter();
    public final Intake intake = new Intake();
    public final Blocker blocker = new Blocker();
    public final Flower flower = new Flower();
    public final Turret turret = new Turret();
    public final Hood hood = new Hood();

    // 위치 공급원: TeleOp = Pinpoint 로컬라이저, 오토 = Pedro Follower. OpMode마다 새로 설정.
    private Localizer localizer;
    private Follower follower;
    private Alliance alliance;

    public KrcRobot() { }

    @Override public Set<Mechanism> getMechanisms() {
        return Set.of(drivetrain, shooter, intake, blocker, flower, turret, hood);
    }

    /** 메커니즘 periodic보다 먼저 불린다 → 터렛이 이번 루프 위치를 쓴다. */
    @Override public void periodic() {
        if (follower != null) follower.update();
        else if (localizer != null) localizer.update();
    }

    // ── OpMode 설정 ──
    public void useLocalizer(Localizer localizer, Alliance alliance) {
        this.localizer = localizer;
        this.follower = null;
        setAlliance(alliance);
    }

    public void useFollower(Follower follower, Alliance alliance) {
        this.follower = follower;
        this.localizer = null;
        setAlliance(alliance);
    }

    /** 위치 없이 쓰는 OpMode(튜닝 등)용. 이전 OpMode의 로컬라이저가 남지 않게 비운다. 터렛은 마지막 각도(처음엔 정면) 유지. */
    public void clearPoseSource() {
        this.follower = null;
        this.localizer = null;
        setAlliance(null);
    }

    private void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        turret.setSources(this::pose, alliance);
    }

    public Pose pose() {
        if (follower != null) return follower.pose();
        if (localizer != null) return localizer.pose();
        return null;
    }

    public void setPose(Pose pose) {
        if (follower != null) follower.setPose(pose);
        else if (localizer != null) localizer.setPose(pose);
    }

    public Alliance alliance() { return alliance; }

    // ── 여러 메커니즘을 묶은 동작 ──

    /** 실행되는 동안 흡입: 인테이크 정방향 + 블로커 닫힘. */
    public Command intakeBalls() {
        return parallel(intake.intake(), blocker.holdClosed());
    }

    /**
     * 실행되는 동안 발사: 슈터 SHOOT_RPM + 블로커 열림, 두 모터가 목표 속도에 도달하면 그때부터 인테이크 급탄.
     * 끝나면 각 메커니즘 기본 커맨드(예열 / 블로커 닫힘 / 인테이크 정지)로 돌아간다.
     */
    public Command shoot() {
        return parallel(
                shooter.spin(),
                blocker.holdOpen(),
                sequential(waitUntil(shooter::atSpeed), intake.feed())
        );
    }

    /** 발사 준비: 슈터 속도 OK + 터렛 추적 중. */
    public boolean readyToShoot() {
        return shooter.atSpeed() && turret.isTracking();
    }
}
