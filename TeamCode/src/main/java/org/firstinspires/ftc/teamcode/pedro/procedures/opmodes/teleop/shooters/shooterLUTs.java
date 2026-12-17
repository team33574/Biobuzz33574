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

        pollenLUT.add(22.1, 1304);
        pollenLUT.add(26, 1328);
        pollenLUT.add(30.2, 1332);
        pollenLUT.add(35, 1372.5);
        pollenLUT.add(38.8, 1380);
        pollenLUT.add(42.4, 1389);
        pollenLUT.add(46.8, 1400);
        pollenLUT.add(50.4, 1444);
        pollenLUT.add(54.1, 1480);
        pollenLUT.add(59.5, 1520);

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
