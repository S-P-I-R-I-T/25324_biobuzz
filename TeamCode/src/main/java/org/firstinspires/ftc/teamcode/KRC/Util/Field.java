package org.firstinspires.ftc.teamcode.KRC.Util;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/** 필드 공통 값 (inch, Pedro 좌표). */
@Configurable
public class Field {
    /** 이 y를 기준으로 로봇과 같은 쪽 셀을 목표로 잡는다. */
    public static double HALF_LINE_Y = 70.75;
    /**
     * 중간 타일 데드존 반폭(inch). |y - HALF_LINE_Y| 가 이 값보다 작으면 터렛 추적을 멈춘다.
     * 12 = 중앙선 위아래 반 타일씩(타일 1장 폭). 중앙 두 줄 타일 전체를 막으려면 24.
     */
    public static double MID_ZONE_HALF_WIDTH = 12;

    /** 목표가 두 셀 사이에서 바뀌는 중간 타일 구역인지. */
    public static boolean inMidZone(Pose robot) {
        return Math.abs(robot.y() - HALF_LINE_Y) < MID_ZONE_HALF_WIDTH;
    }
}
