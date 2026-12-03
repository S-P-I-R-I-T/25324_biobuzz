package org.firstinspires.ftc.teamcode.KRC.Opmodes.Auto;

import com.pedropathing.api.PoseFactory;

import org.firstinspires.ftc.teamcode.KRC.Util.Alliance;
import org.firstinspires.ftc.teamcode.KRC.Robot.KrcRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "KRC Red Auto", group = "KRC", preselectTeleop = "KRC Red")
public class KrcRedAuto extends KrcAuto {
    public KrcRedAuto(KrcRobot robot) { super(robot, Alliance.RED, route()); }

    private static Route route() {
        PoseFactory p = PoseFactory.degrees();
        Route r = new Route();
        r.start = p.of(58.2, 8.7, 90);
        r.shotGoIntake = p.of(14.5, 46.5, 180);
        r.flowerIntake = p.of(13.2, 46.5, 180);
        r.goShot = p.of(58.2, 126.5736, -90);
        r.goShotControl = p.of(32.1676, 110.7778, 0);
        r.goIntake = p.of(47, 124, 90);
        r.goIntakeControl = p.of(54.0744, 113.5596, 0);
        r.flowerIntake2 = p.of(47, 126, 90);
        r.goShot2 = p.of(58.2, 126.57, -90);
        r.goShot2Control = p.of(50.1477, 107.7112, 0);
        r.parking = p.of(15.0125, 118.725, 0);
        return r;
    }
}
