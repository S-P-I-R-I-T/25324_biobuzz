package org.firstinspires.ftc.teamcode.KRC.Opmodes.Auto;

import com.pedropathing.api.PoseFactory;

import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "KRC Blue Auto", group = "KRC", preselectTeleop = "KRC Blue")
public class KrcBlueAuto extends KrcAuto {
    public KrcBlueAuto(KrcRobot robot) { super(robot, Alliance.BLUE, route()); }

    private static Route route() {
        PoseFactory p = PoseFactory.degrees();
        Route r = new Route();
        r.start = p.of(83.3, 132.3, 270);
        r.shotGoIntake = p.of(126, 94.5, 0);
        r.flowerIntake = p.of(128.25, 94.5, 0);
        r.goShot = p.of(85.4573, 14.4264, 90);
        r.goShotControl = p.of(109.3324, 30.2222, 0);
        r.goIntake = p.of(94.5, 18, 270);
        r.goIntakeControl = p.of(87.4256, 27.4404, 0);
        r.flowerIntake2 = p.of(94.5, 16.2, 270);
        r.goShot2 = p.of(85.46, 14.43, 90);
        r.goShot2Control = p.of(91.3523, 33.2888, 0);
        r.parking = p.of(127.1612, 24.1857, 180);
        return r;
    }
}
