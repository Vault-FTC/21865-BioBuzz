package org.firstinspires.ftc.teamcode.navigation;

/**
 * Where the robot is allowed to drive in auto, in field inches (the same X/Y as Pedro and the Pedro visualizer).
 *
 * <p>The robot's CENTER is what we check, so every rectangle here is made bigger by ROBOT_RADIUS on each side.
 * Example: the hive's real edge is at x = 47. The robot's center can't get closer than about 9 in to it (half the
 * robot), so the no-go area for the center starts at 47 - 9 = 38.
 *
 * <p>Other classes ask this one questions, they don't change it:
 * <pre>
 *   FieldMap.isAllowed(90, 60)   true if the robot's center can be at (90, 60)
 * </pre>
 * Everything is static (like FieldConstants), because there's only one field.
 */
public class FieldMap {

    // ---------------------------------------------------------------------------------------------
    // ROBOT SIZE
    // TODO: half your robot's width (or length, whichever is bigger) plus a couple of inches of safety, in inches.
    // ---------------------------------------------------------------------------------------------
    public static final double ROBOT_RADIUS = 0;

    // ---------------------------------------------------------------------------------------------
    // A RECTANGLE: the one shape we need. Defined by its left, right, bottom and top edges.
    // ---------------------------------------------------------------------------------------------
    public static class Rect {
        public final double minX, maxX, minY, maxY;

        public Rect(double minX, double maxX, double minY, double maxY) {
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
        }

        // TODO: return true if the point (x, y) is inside this rectangle.
        //       Hint: x has to be between minX and maxX, AND y has to be between minY and maxY.
        public boolean contains(double x, double y) {
            // your work in progress (doesn't compile yet, so it's commented out): if (x > minX && < maxX)
            return false;
        }

        // TODO: return a NEW Rect that is `by` inches bigger on every side (used to add ROBOT_RADIUS).
        //       Hint: which edges get smaller and which get bigger?
        public Rect grow(double by) {
            return this;
        }
    }

    // ---------------------------------------------------------------------------------------------
    // THE ALLOWED AREA: our half of the field, inside the walls (shrunk by ROBOT_RADIUS so the robot doesn't hit
    // the wall). The whole field is 0 to 144 in both directions. Which side of the midline is ours depends on
    // alliance, so there are two.
    // TODO: fill in the numbers. Blue is the side with the bigger X (your blue autos shoot from x = 82.5).
    // ---------------------------------------------------------------------------------------------
    public static final Rect BLUE_SIDE = new Rect(0, 0, 0, 0);
    public static final Rect RED_SIDE = new Rect(0, 0, 0, 0);

    // ---------------------------------------------------------------------------------------------
    // NO-GO AREAS (keep-outs): the hive, flowers, your partner's spot. Write the REAL edges here (read them off the
    // Pedro visualizer by hovering), then .grow(ROBOT_RADIUS) adds the robot's size for you.
    // TODO: fill in the hive's edges.
    // TODO: add the partner rectangle (blue) and anything else, one line each, the same way.
    // ---------------------------------------------------------------------------------------------
    public static final Rect HIVE = new Rect(0, 0, 0, 0).grow(ROBOT_RADIUS);

    public static final Rect[] KEEP_OUTS = {
            HIVE,
            // add the others here
    };

    // ---------------------------------------------------------------------------------------------
    // THE QUESTION EVERYTHING ELSE ASKS
    // TODO: return true only if (x, y) is inside our side AND not inside any keep-out.
    //       Hint: pick BLUE_SIDE or RED_SIDE using isBlue, check it, then loop over KEEP_OUTS
    //       ("for (Rect r : KEEP_OUTS)") and return false as soon as one contains the point.
    // ---------------------------------------------------------------------------------------------
    public static boolean isAllowed(double x, double y, boolean isBlue) {
        return false;
    }
}
