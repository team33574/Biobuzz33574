package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import com.seattlesolvers.solverslib.util.InterpLUT;

public class shooterLUTs {
    private static final InterpLUT nectarLUT = new InterpLUT();
    private static final InterpLUT pollenLUT = new InterpLUT();
    private static boolean initialized = false;

    public static void init() {
        if (initialized) return;

        nectarLUT.add(30.2, 1485);
        nectarLUT.add(36, 1520);
        nectarLUT.add(42.7, 1435);
        nectarLUT.add(44.6, 1436);
        nectarLUT.add(49.6, 1465);
        nectarLUT.add(66, 1600);
        nectarLUT.createLUT();

        pollenLUT.add(19.9, 1329);
        pollenLUT.add(26, 1346.2);
        pollenLUT.add(30.2, 1370);
        pollenLUT.add(34.4, 1392.8);
        pollenLUT.add(38.2, 1445);
        pollenLUT.add(42.3, 1484);
        pollenLUT.add(47.2, 1491.5);
        pollenLUT.add(51.9, 1600);
        pollenLUT.createLUT();

        initialized = true;
    }

    public static double getNectarVelocity(double distanceInches) {
        init(); //safety
        return nectarLUT.get(distanceInches);
    }

    public static double getPollenVelocity(double distanceInches) {
        init();
        return pollenLUT.get(distanceInches);
    }
}
