package org.firstinspires.ftc.teamcode.helpers;

/**
 * Pure turret aiming math. No hardware classes in here so it can be unit tested
 * on a laptop (see TurretMathTest).
 *
 * All angles are in degrees, positive counter-clockwise seen from above.
 */
public final class TurretMath {

    private TurretMath() {
    }

    /**
     * Direction to the target in the field frame, from one camera measurement.
     *
     * @param headingDeg robot heading when the frame was captured
     * @param turretDeg  turret angle when the frame was captured
     * @param bearingDeg tag bearing reported by the camera for that frame
     */
    public static double fieldAimDeg(double headingDeg, double turretDeg, double bearingDeg) {
        return TurretConstants.HEADING_SIGN * headingDeg
                + turretDeg
                + TurretConstants.BEARING_SIGN * bearingDeg
                + TurretConstants.BEARING_OFFSET_DEG;
    }

    /** Turret angle that points along fieldAimDeg at the current robot heading. */
    public static double turretTargetDeg(double fieldAimDeg, double headingDeg) {
        return fieldAimDeg - TurretConstants.HEADING_SIGN * headingDeg;
    }

    /**
     * Moves a target angle into the turret's travel. If the same direction can be
     * reached a full turn away inside the limits, that angle is used (the closest
     * one to the current angle). Otherwise the nearer limit is returned.
     */
    public static double wrapIntoLimits(
            double targetDeg, double currentDeg, double minDeg, double maxDeg) {

        // Smallest equivalent angle that is >= minDeg
        double candidate = targetDeg - 360.0 * Math.floor((targetDeg - minDeg) / 360.0);

        double best = Double.NaN;
        for (; candidate <= maxDeg; candidate += 360.0) {
            if (Double.isNaN(best)
                    || Math.abs(candidate - currentDeg) < Math.abs(best - currentDeg)) {
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) {
            return best;
        }

        return circularDistance(targetDeg, minDeg) <= circularDistance(targetDeg, maxDeg)
                ? minDeg
                : maxDeg;
    }

    /**
     * Motor power to hold the turret on a moving target angle.
     *
     * @param errorDeg             target angle minus current angle
     * @param measuredVelDegPerSec turret speed from the motor encoder
     * @param targetVelDegPerSec   how fast the target angle is moving
     * @return power in the direction that increases turret degrees
     */
    public static double holdPower(
            double errorDeg, double measuredVelDegPerSec, double targetVelDegPerSec) {

        double power = TurretConstants.kP * errorDeg
                + TurretConstants.kD * (targetVelDegPerSec - measuredVelDegPerSec)
                + TurretConstants.kV * targetVelDegPerSec;

        if (Math.abs(errorDeg) > TurretConstants.ANGLE_TOLERANCE_DEG) {
            power += TurretConstants.kS * Math.signum(errorDeg);
        }

        return Math.max(-TurretConstants.MAX_TRACK_POWER,
                Math.min(TurretConstants.MAX_TRACK_POWER, power));
    }

    private static double circularDistance(double aDeg, double bDeg) {
        double d = Math.abs(aDeg - bDeg) % 360.0;
        return d > 180.0 ? 360.0 - d : d;
    }
}
