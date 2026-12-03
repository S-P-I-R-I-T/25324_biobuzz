package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Hood;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Locale;
import java.util.function.DoubleSupplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Hood.MIN / MAX / POSITION 찾기. 튜너에서는 MIN/MAX 제한 없이 움직인다.
 *
 * <pre>
 * RT   누르는 동안 실제 발사 (SHOOT_RPM, 속도 도달 후 급탄) → 지금 후드 위치로 슛 확인
 * </pre>
 * 순서: 천천히 내려서 기구 끝 직전 → MIN 저장, 올려서 끝 직전 → MAX 저장,
 *      RT로 쏴 보며 잘 들어가는 위치 → POSITION 저장.
 * 끝에 닿아 서보가 "웅" 소리를 내면 바로 한 스텝 물러날 것 (서보 과열).
 * (공통 버튼은 ServoTuner 참고)
 */
@NextTeleop(name = "KRC Hood Tuner", group = "KRC Calib")
public class HoodTuner extends ServoTuner {
    public HoodTuner(KrcRobot robot) {
        super(robot, "Hood", "Hood.java",
                new Preset("POSITION", () -> Hood.POSITION, v -> Hood.POSITION = v),
                new Preset("MIN", () -> Hood.MIN, v -> Hood.MIN = v),
                new Preset("MAX", () -> Hood.MAX, v -> Hood.MAX = v));
    }

    @Override protected Command holdCommand(DoubleSupplier position) { return robot.hood.holdUnlimited(position); }

    @Override protected void bindExtra(CommandGamepad gp) {
        gp.rightTrigger().isOver(0.5).whileTrue(robot.shoot());
    }

    @Override protected void logExtra() {
        boolean outside = position() < Hood.MIN || position() > Hood.MAX;
        if (outside) Telemetry.log("⚠", "MIN~MAX 밖 (TeleOp에서는 이 범위로 잘림)");
        Telemetry.log("슈터", String.format(Locale.US, "L %.0f / R %.0f / 목표 %.0f  %s   (RT 발사)",
                robot.shooter.leftRpm(), robot.shooter.rightRpm(), robot.shooter.targetRpm(),
                robot.shooter.atSpeed() ? "OK" : ""));
    }
}
