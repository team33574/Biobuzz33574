package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import com.seattlesolvers.solverslib.util.InterpLUT;

public class shooterLUTs {
    private static final InterpLUT nectarLUT = new InterpLUT();
    private static final InterpLUT pollenLUT = new InterpLUT();
    private static boolean initialized = false;

    public static void init() {
        if (initialized) return;

        nectarLUT.add(25.7, 1674);
        nectarLUT.add(29.4, 1712);
        nectarLUT.add(34.8, 1770);
        nectarLUT.add(38.3, 1800);
        nectarLUT.add(49.6, 1465);
        nectarLUT.add(66, 1600);
        nectarLUT.createLUT();

        pollenLUT.add(22.1, 1304);
        pollenLUT.add(25.9, 1353);
        pollenLUT.add(30.5, 1370);
        pollenLUT.add(35.2, 1414);
        pollenLUT.add(38.2, 1438);
        pollenLUT.add(42.3, 1478);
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
