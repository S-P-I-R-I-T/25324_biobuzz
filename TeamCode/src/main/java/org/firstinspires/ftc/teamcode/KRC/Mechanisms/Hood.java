package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/**
 * hood 서보 (발사 각도).
 * 지금은 기본 커맨드가 POSITION에 가만히 고정 (TeleOp / 오토 / 슈터 튜너 모두).
 * 나중에 거리별 자동 조절을 붙일 때는 hold(거리 → 위치 함수)를 스케줄하면 된다 (MIN~MAX로 제한됨).
 * 값은 KLA 후드 값으로 시작했으니 KRC Hood Tuner로 다시 찾을 것.
 */
@Configurable
public class Hood implements Mechanism {
    /** 고정 위치. */
    public static double POSITION = 0.84;
    /** 안전 범위 (기구가 걸리지 않는 끝). hold()는 이 안으로 제한한다. */
    public static double MIN = 0.80, MAX = 0.97;

    private final NextServo servo = new NextServo("hood", 0.0005);

    private double commanded = Double.NaN;

    @Override public Command getDefaultCommand() { return hold(() -> POSITION); }

    /** 실행되는 동안 공급받은 위치 유지 (MIN~MAX로 제한). */
    public Command hold(DoubleSupplier position) {
        return infinite(() -> set(Math.max(MIN, Math.min(MAX, position.getAsDouble()))));
    }

    /** 튜너 전용: MIN/MAX 제한 없이 (0~1만). MIN/MAX 자체를 찾을 때 사용. */
    public Command holdUnlimited(DoubleSupplier position) {
        return infinite(() -> set(position.getAsDouble()));
    }

    private void set(double pos) {
        commanded = Math.max(0, Math.min(1, pos));
        servo.setPosition(commanded);
    }

    /** 마지막으로 보낸 위치 (아직 없으면 NaN). */
    public double position() { return commanded; }
}
