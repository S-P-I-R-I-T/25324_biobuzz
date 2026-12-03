package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Blocker;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Locale;
import java.util.function.DoubleSupplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Blocker.CLOSE / OPEN 찾기.
 * RT를 누르는 동안 인테이크가 돌아서, CLOSE 위치에서 공이 실제로 막히는지 확인할 수 있다.
 * (공통 버튼은 ServoTuner 참고)
 */
@NextTeleop(name = "KRC Blocker Tuner", group = "KRC Calib")
public class BlockerTuner extends ServoTuner {
    public BlockerTuner(KrcRobot robot) {
        super(robot, "Blocker", "Blocker.java",
                new Preset("CLOSE", () -> Blocker.CLOSE, v -> Blocker.CLOSE = v),
                new Preset("OPEN", () -> Blocker.OPEN, v -> Blocker.OPEN = v));
    }

    @Override protected Command holdCommand(DoubleSupplier position) { return robot.blocker.hold(position); }

    @Override protected void bindExtra(CommandGamepad gp) {
        gp.rightTrigger().isOver(0.5).whileTrue(robot.intake.intake());
    }

    @Override protected void logExtra() {
        Telemetry.log("인테이크", String.format(Locale.US, "%.2f   (RT 누르는 동안 흡입 → 막히는지 확인)", robot.intake.power()));
    }
}
