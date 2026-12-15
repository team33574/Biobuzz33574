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

        pollenLUT.add(22.1, 1329);
        pollenLUT.add(27.6, 1342);
        pollenLUT.add(30.2, 1360);
        pollenLUT.add(35.9, 1368.5);
        pollenLUT.add(41.5, 1433.5);
        pollenLUT.add(44.2, 1453);
        pollenLUT.add(49.4, 1467);
        pollenLUT.add(65.8, 1635);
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
