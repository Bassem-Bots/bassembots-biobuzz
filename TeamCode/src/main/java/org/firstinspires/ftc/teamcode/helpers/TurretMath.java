package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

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
        return TurretConfig.HEADING_SIGN * headingDeg
                + turretDeg
                + TurretConfig.BEARING_SIGN * bearingDeg
                + TurretConfig.BEARING_OFFSET_DEG;
    }

    /**
     * Left/right angle to a tag as the turret sees it, from a camera that is tilted
     * up. The camera's own "bearing" is measured in its tilted picture, so it is too
     * big for tags low in the picture and too small for tags high in it. This uses
     * the tag's position to undo the tilt.
     *
     * @param x        tag position right of the camera (ftcPose.x)
     * @param y        tag position out along the lens (ftcPose.y)
     * @param z        tag position above the lens line (ftcPose.z)
     * @param pitchDeg how far the camera is tilted up from level
     * @return degrees, positive = tag is to the left, same convention as ftcPose.bearing
     */
    public static double levelBearingDeg(double x, double y, double z, double pitchDeg) {
        double pitch = Math.toRadians(pitchDeg);
        double levelForward = y * Math.cos(pitch) - z * Math.sin(pitch);
        return Math.toDegrees(Math.atan2(-x, levelForward));
    }

    /** Turret angle that points along fieldAimDeg at the current robot heading. */
    public static double turretTargetDeg(double fieldAimDeg, double headingDeg) {
        return fieldAimDeg - TurretConfig.HEADING_SIGN * headingDeg;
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

        double power = TurretConfig.kP * errorDeg
                + TurretConfig.kD * (targetVelDegPerSec - measuredVelDegPerSec)
                + TurretConfig.kV * targetVelDegPerSec;

        if (Math.abs(errorDeg) > TurretConfig.ANGLE_TOLERANCE_DEG) {
            power += TurretConfig.kS * Math.signum(errorDeg);
        }

        return Math.max(-TurretConfig.MAX_TRACK_POWER,
                Math.min(TurretConfig.MAX_TRACK_POWER, power));
    }

    /** Wraps an angle difference into -180..180 degrees. */
    public static double wrap180(double deg) {
        return deg - 360.0 * Math.round(deg / 360.0);
    }

    /**
     * Moves the aim part of the way toward a new measurement. The difference is
     * taken the short way round, so a measurement that is the same direction a
     * full turn away (the turret went round the long way) does not move the aim.
     *
     * @param alpha 0..1, how much of the new measurement to take
     */
    public static double blendAim(double aimDeg, double measuredDeg, double alpha) {
        return aimDeg + alpha * wrap180(measuredDeg - aimDeg);
    }

    /** True if two angles point the same way (equal, or whole turns apart). */
    public static boolean sameDirection(double aDeg, double bDeg) {
        return Math.abs(wrap180(aDeg - bDeg)) < 1e-6;
    }

    private static double circularDistance(double aDeg, double bDeg) {
        return Math.abs(wrap180(aDeg - bDeg));
    }
}
