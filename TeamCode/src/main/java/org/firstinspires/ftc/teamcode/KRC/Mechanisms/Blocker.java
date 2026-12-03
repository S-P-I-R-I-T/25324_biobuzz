package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/** blocker 서보. 기본 = 닫힘(인테이크 중 공이 슈터로 안 넘어가게), 발사 커맨드가 잡고 있는 동안만 열림. */
@Configurable
public class Blocker implements Mechanism {
    public static double OPEN = 0.99;
    public static double CLOSE = 0.91;

    // 캐시 허용오차를 작게: 튜너에서 0.001 단위로 바꿔도 실제로 서보에 써지게
    private final NextServo servo = new NextServo("blocker", 0.0005);

    @Override public Command getDefaultCommand() { return holdClosed(); }

    public Command holdOpen() { return hold(() -> OPEN); }
    public Command holdClosed() { return hold(() -> CLOSE); }

    /** 실행되는 동안 공급받은 위치 유지 (튜너용). */
    public Command hold(DoubleSupplier position) {
        return infinite(() -> servo.setPosition(Math.max(0, Math.min(1, position.getAsDouble()))));
    }

    public double position() { return servo.getPosition(); }
    public boolean isOpen() { return Math.abs(servo.getPosition() - OPEN) < 1e-3; }
}
