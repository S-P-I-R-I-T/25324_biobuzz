package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/**
 * flowerL / flowerR 서보 (플라워에 있는 공 인테이크용).
 * flowerR을 REVERSE로 두고 같은 값을 넣으므로 두 서보가 같은 만큼 반대 방향으로 움직인다.
 * 값은 KLA(flower 1개) 값으로 시작했으니 KRC Flower Tuner로 다시 찾을 것.
 */
@Configurable
public class Flower implements Mechanism {
    public static double INIT = 0.465;
    public static double OPEN = 0.945;
    public static double CLOSE = 0.7;
    /** 조립 오차 보정: flowerR에만 더하는 값. */
    public static double R_TRIM = 0.0;

    // 캐시 허용오차를 작게: 튜너에서 0.001 단위로 바꿔도 실제로 서보에 써지게
    private final NextServo left = new NextServo("flowerL", 0.0005);
    private final NextServo right = new NextServo("flowerR", 0.0005, NextMotor.Direction.REVERSE);

    private double position = INIT;

    private void set(double pos) {
        position = pos;
        left.setPosition(clamp(pos));
        right.setPosition(clamp(pos + R_TRIM));
    }

    // 위치형 서보라 한 번 쓰면 유지되므로 instant. 기본 커맨드 없음 → 마지막 위치 유지.
    public Command init() { return instant(() -> set(INIT)); }
    public Command open() { return instant(() -> set(OPEN)); }
    public Command close() { return instant(() -> set(CLOSE)); }

    /** 실행되는 동안 공급받은 위치 유지 (튜너용, R_TRIM도 실시간 반영). */
    public Command hold(DoubleSupplier position) { return infinite(() -> set(position.getAsDouble())); }

    public double position() { return position; }

    private static double clamp(double v) { return Math.max(0, Math.min(1, v)); }
}
