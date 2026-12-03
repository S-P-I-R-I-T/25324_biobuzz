package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

/** intake 모터. 기본 커맨드 = 정지, 나머지는 실행되는 동안만 동작. */
@Configurable
public class Intake implements Mechanism {
    public static double INTAKE_POWER = 0.7;
    public static double OUTTAKE_POWER = -0.4;
    /** 발사할 때 공 밀어 넣는 파워. */
    public static double FEED_POWER = 0.7;

    private final NextMotor motor = new NextMotor("intake");

    public Intake() {
        motor.setDirection(NextMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override public Command getDefaultCommand() { return infinite(() -> motor.setThrottle(0)); }

    public Command intake() { return infinite(() -> motor.setThrottle(INTAKE_POWER)); }
    public Command outtake() { return infinite(() -> motor.setThrottle(OUTTAKE_POWER)); }
    public Command feed() { return infinite(() -> motor.setThrottle(FEED_POWER)); }

    public double power() { return motor.getThrottle(); }
}
