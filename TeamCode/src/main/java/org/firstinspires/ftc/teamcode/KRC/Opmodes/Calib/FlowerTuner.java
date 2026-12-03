package org.firstinspires.ftc.teamcode.KRC.Opmodes.Calib;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KRC.Mechanisms.Flower;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import java.util.Locale;
import java.util.function.DoubleSupplier;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Flower.INIT / OPEN / CLOSE / R_TRIM 찾기. flowerL·flowerR이 같이(대칭으로) 움직인다.
 *
 * <pre>
 * Y / X   R_TRIM + / − (한 스텝) : 오른쪽만 살짝 더/덜 → 좌우가 똑같이 벌어지게 맞추기
 * RT      누르는 동안 인테이크 흡입 (플라워 공이 실제로 들어오는지 확인)
 * </pre>
 * 순서: R_TRIM부터 맞춰 좌우 대칭을 만든 뒤 INIT → OPEN → CLOSE 저장. (공통 버튼은 ServoTuner 참고)
 */
@NextTeleop(name = "KRC Flower Tuner", group = "KRC Calib")
public class FlowerTuner extends ServoTuner {
    public FlowerTuner(KrcRobot robot) {
        super(robot, "Flower", "Flower.java",
                new Preset("INIT", () -> Flower.INIT, v -> Flower.INIT = v),
                new Preset("OPEN", () -> Flower.OPEN, v -> Flower.OPEN = v),
                new Preset("CLOSE", () -> Flower.CLOSE, v -> Flower.CLOSE = v));
    }

    @Override protected Command holdCommand(DoubleSupplier position) { return robot.flower.hold(position); }

    @Override protected void bindExtra(CommandGamepad gp) {
        gp.y().onTrue(instant(() -> trim(+1)));
        gp.x().onTrue(instant(() -> trim(-1)));
        gp.rightTrigger().isOver(0.5).whileTrue(robot.intake.intake());
    }

    private void trim(int sign) {
        Flower.R_TRIM = round3(Flower.R_TRIM + sign * step());
        setLastAction(String.format(Locale.US, "R_TRIM = %+.3f", Flower.R_TRIM));
    }

    @Override protected void logExtra() {
        double l = position(), r = position() + Flower.R_TRIM;
        Telemetry.log("R_TRIM", String.format(Locale.US, "%+.3f   (Y/X로 조정)", Flower.R_TRIM));
        Telemetry.log("실제 명령", String.format(Locale.US, "flowerL %.3f   flowerR %.3f (REVERSE → 실제 %.3f)", l, r, 1 - r));
        Telemetry.log("인테이크", String.format(Locale.US, "%.2f   (RT 누르는 동안 흡입)", robot.intake.power()));
    }

    @Override protected String copyExtra() {
        return String.format(Locale.US, "R_TRIM = %.3f;", Flower.R_TRIM);
    }
}
