package org.firstinspires.ftc.teamcode.helpers;

/**
 * One camera picture's view of one goal tag group: where the goal is and which way
 * it faces, measured from the camera. No hardware classes in here so TipJudge can
 * be unit tested on a laptop.
 */
public final class GoalSighting {

    /** Tag group name, for example "RED SCORING" */
    public final String name;
    /** How many of the group's four tags the picture showed, 25 to 100 */
    public final int percentFound;
    /** How far left or right of the shooting line the goal is, in degrees */
    public final double offCenterDeg;
    /** Position of the goal opening in inches */
    public final double x, y, z;
    /** Which way the tags face: a 3 x 3 rotation, row by row (9 numbers) */
    public final double[] rotation;

    public GoalSighting(String name, int percentFound, double offCenterDeg,
                        double x, double y, double z, double[] rotation) {
        this.name = name;
        this.percentFound = percentFound;
        this.offCenterDeg = offCenterDeg;
        this.x = x;
        this.y = y;
        this.z = z;
        this.rotation = rotation;
    }
}
