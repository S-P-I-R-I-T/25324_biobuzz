package org.firstinspires.ftc.teamcode.KRC.Util;

import android.graphics.Color;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Blinker;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/** 허브 LED: 평소 무지개, 발사 준비되면 초록. 끝날 때 restore()로 원래 색 복구. */
@Configurable
public class HubLed {
    public static int STEP_MS = 120;

    private static Boolean shownReady = null;

    public static void rainbow(HardwareMap hardwareMap) {
        shownReady = false;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.pushPattern(rainbowPattern(hub));
    }

    /** 바뀔 때만 허브에 보냄. */
    public static void showReady(HardwareMap hardwareMap, boolean ready) {
        if (shownReady != null && shownReady == ready) return;
        shownReady = ready;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (ready) hub.setConstant(Color.GREEN);
            else hub.setPattern(rainbowPattern(hub));
        }
    }

    public static void restore(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.patternStackNotEmpty()) hub.popPattern();
        }
        shownReady = null;
    }

    private static List<Blinker.Step> rainbowPattern(LynxModule hub) {
        int steps = Math.max(2, Math.min(16, hub.getBlinkerPatternMaxLength()));
        List<Blinker.Step> pattern = new ArrayList<>();
        for (int i = 0; i < steps; i++) {
            int color = Color.HSVToColor(new float[]{360f * i / steps, 1f, 1f});
            pattern.add(new Blinker.Step(color, STEP_MS, TimeUnit.MILLISECONDS));
        }
        return pattern;
    }
}
