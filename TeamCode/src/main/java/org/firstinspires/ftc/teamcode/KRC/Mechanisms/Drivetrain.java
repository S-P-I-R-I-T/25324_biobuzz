package org.firstinspires.ftc.teamcode.KRC.Mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.function.DoubleSupplier;

import dev.nextftc.control.filters.SlewRateLimiter;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

/**
 * 메카넘 드라이브 (fl, fr, rl, rr).
 * 기본 커맨드가 없으므로 오토에서는 Pedro가 모터를 직접 제어하고, TeleOp에서만 fieldCentric()을 스케줄한다.
 *
 * <pre>
 * 왼쪽 스틱      필드 기준 이동
 * 오른쪽 스틱    기울인 방향으로 로봇 헤딩 돌리기 (스냅 방향, KLA IMU 드라이브와 동일)
 * D-pad 좌/우    제자리 회전 (오른쪽 스틱보다 우선)
 * LT            느리게        (SLOW_LT)
 * RT            더 느리게     (SLOW_RT)
 * LT + RT       더 더 느리게  (SLOW_BOTH)
 * </pre>
 *
 * 바퀴 파워마다 슬루 레이트 리미터를 걸어 급가속·급반전 때 전류 피크로 배터리 전압이 떨어지는 것(브라운아웃)을 막는다.
 */
@Configurable
public class Drivetrain implements Mechanism {
    public static double STICK_DEADBAND = 0.1;

    // ── 감속 (트리거) ──
    public static double TRIGGER_THRESHOLD = 0.5;
    public static double SLOW_LT = 0.6;
    public static double SLOW_RT = 0.4;
    public static double SLOW_BOTH = 0.25;

    // ── 스냅 방향 (오른쪽 스틱) ──
    /** 오른쪽 스틱을 이만큼 이상 기울여야 헤딩 목표로 인식. */
    public static double HEADING_STICK_THRESHOLD = 0.5;
    /** 오차가 이 각도(°) 이상이면 최대 회전, 안쪽이면 비례로 줄어듦. */
    public static double HEADING_SLOW_DEG = 50;
    /** 이 오차(°) 안이면 회전 안 함. */
    public static double HEADING_TOLERANCE_DEG = 1.5;
    public static double MAX_TURN = 1.0;

    // ── 슬루 레이트 리미터 ──
    /** 바퀴 파워 최대 변화량(초당). 4 = 0→풀파워 0.25초. 낮출수록 부드럽고 전압 강하 적음. */
    public static double SLEW_RATE_PER_SEC = 4.0;

    public final NextMotor fl = new NextMotor("fl");
    public final NextMotor fr = new NextMotor("fr");
    public final NextMotor rl = new NextMotor("rl");
    public final NextMotor rr = new NextMotor("rr");

    private final SlewRateLimiter flSlew = new SlewRateLimiter(SLEW_RATE_PER_SEC, -SLEW_RATE_PER_SEC);
    private final SlewRateLimiter frSlew = new SlewRateLimiter(SLEW_RATE_PER_SEC, -SLEW_RATE_PER_SEC);
    private final SlewRateLimiter rlSlew = new SlewRateLimiter(SLEW_RATE_PER_SEC, -SLEW_RATE_PER_SEC);
    private final SlewRateLimiter rrSlew = new SlewRateLimiter(SLEW_RATE_PER_SEC, -SLEW_RATE_PER_SEC);

    private double speed = 1.0;
    /** 드라이버 기준 "앞" 방향의 로봇 heading(rad). */
    private double driverForwardHeading = 0;
    private Double targetHeadingDeg = null;

    public Drivetrain() {
        fl.setDirection(NextMotor.Direction.REVERSE);
        rl.setDirection(NextMotor.Direction.REVERSE);
        for (NextMotor m : new NextMotor[]{fl, fr, rl, rr}) m.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * TeleOp 필드 기준 주행.
     * @param headingRad 로봇 heading(rad, 반시계 +). 로컬라이저 값을 넣는다.
     */
    public Command fieldCentric(Gamepad gamepad, DoubleSupplier headingRad) {
        return infinite(() -> {
                    double h = headingRad.getAsDouble() - driverForwardHeading;   // 드라이버 기준 heading

                    // 이동: 왼쪽 스틱을 드라이버 기준 → 로봇 기준으로 회전
                    double x = deadband(gamepad.left_stick_x);
                    double y = deadband(-gamepad.left_stick_y);
                    double strafe = x * Math.cos(-h) - y * Math.sin(-h);
                    double forward = x * Math.sin(-h) + y * Math.cos(-h);

                    // 회전: D-pad 우선, 아니면 오른쪽 스틱 방향으로 스냅
                    double turn = 0;
                    targetHeadingDeg = null;
                    if (gamepad.dpad_left || gamepad.dpad_right) {
                        turn = (gamepad.dpad_right ? 1 : 0) - (gamepad.dpad_left ? 1 : 0);
                    } else {
                        double sx = gamepad.right_stick_x, sy = -gamepad.right_stick_y;
                        if (Math.hypot(sx, sy) >= HEADING_STICK_THRESHOLD) {
                            // 스틱 위 = 0°(드라이버 정면), 왼쪽 = +90°(반시계)
                            targetHeadingDeg = Math.toDegrees(Math.atan2(-sx, sy));
                            turn = headingTurn(targetHeadingDeg, Math.toDegrees(h));
                        }
                    }

                    speed = speedFromTriggers(gamepad);
                    drive(forward, strafe, turn);
                })
                .setStart(this::resetSlew)
                .setEnd(end -> stopNow());
    }

    /** 목표 헤딩까지 비례 회전. 반환값 + = 시계 방향 (drive()의 turn과 같은 부호). */
    private static double headingTurn(double targetDeg, double currentDeg) {
        double error = Math.IEEEremainder(targetDeg - currentDeg, 360);   // -180 ~ 180, + = 반시계로 가야 함
        if (Math.abs(error) <= HEADING_TOLERANCE_DEG) return 0;
        double ccw = Math.abs(error) >= HEADING_SLOW_DEG ? Math.signum(error) : error / HEADING_SLOW_DEG;
        return -ccw * MAX_TURN;
    }

    private static double speedFromTriggers(Gamepad gamepad) {
        boolean lt = gamepad.left_trigger > TRIGGER_THRESHOLD;
        boolean rt = gamepad.right_trigger > TRIGGER_THRESHOLD;
        if (lt && rt) return SLOW_BOTH;
        if (rt) return SLOW_RT;
        if (lt) return SLOW_LT;
        return 1.0;
    }

    /** 로봇 기준 (forward, strafe, turn + = 시계) → 바퀴 파워 (슬루 제한 적용). */
    public void drive(double forward, double strafe, double turn) {
        double d = Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        updateSlewLimits();
        fl.setThrottle(clamp(flSlew.calculate((forward + strafe + turn) / d * speed)));
        fr.setThrottle(clamp(frSlew.calculate((forward - strafe - turn) / d * speed)));
        rl.setThrottle(clamp(rlSlew.calculate((forward - strafe + turn) / d * speed)));
        rr.setThrottle(clamp(rrSlew.calculate((forward + strafe - turn) / d * speed)));
    }

    /** 커맨드 종료(OpMode 끝 등) 때는 슬루 없이 바로 정지. */
    private void stopNow() {
        for (NextMotor m : new NextMotor[]{fl, fr, rl, rr}) m.setThrottle(0);
        resetSlew();
    }

    private void resetSlew() {
        for (SlewRateLimiter s : new SlewRateLimiter[]{flSlew, frSlew, rlSlew, rrSlew}) s.reset(0);
    }

    private void updateSlewLimits() {
        for (SlewRateLimiter s : new SlewRateLimiter[]{flSlew, frSlew, rlSlew, rrSlew}) {
            s.setPositiveRateLimit(SLEW_RATE_PER_SEC);
            s.setNegativeRateLimit(-SLEW_RATE_PER_SEC);
        }
    }

    /** 지금 로봇이 보는 방향을 드라이버 "앞"으로 (KLA의 imu.resetYaw()와 같은 역할). */
    public void setDriverForward(double headingRad) { driverForwardHeading = headingRad; }

    public double speed() { return speed; }
    /** 스냅 방향 목표(°, 드라이버 기준). 오른쪽 스틱을 안 쓰면 null. */
    public Double targetHeadingDeg() { return targetHeadingDeg; }

    private static double deadband(double v) { return Math.abs(v) < STICK_DEADBAND ? 0 : v; }
    private static double clamp(double v) { return Math.max(-1, Math.min(1, v)); }
}
