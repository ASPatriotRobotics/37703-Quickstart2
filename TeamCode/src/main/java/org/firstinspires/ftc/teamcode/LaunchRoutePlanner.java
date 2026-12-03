package org.firstinspires.ftc.teamcode;

/*
 * ============================================================================================
 *  LAUNCH ROUTE PLANNER — picks a route that won't hit the hive barriers.
 * ============================================================================================
 *  Plain Java, no robot hardware, so it can be tested on a laptop.
 *
 *  The only obstacles are the two non-traversable barriers beside the hives (the robot can
 *  drive under/through the hives themselves). Each barrier is grown by CLEARANCE inches, which
 *  covers half the robot's diagonal (~11.3" for a 16" square robot, since it may be turning)
 *  plus a little margin for odometry error.
 *
 *  plan() tries, in order:
 *    1. a straight line,
 *    2. a route through ONE waypoint (the shortest clear one),
 *  and returns null if nothing is clear (the robot should NOT auto-drive; the driver
 *  drives a little and tries again).
 *
 *  Coordinates from a visualizer screenshot (about +/- 2"). Same numbers for both alliances
 *  (this year's field is rotated 180 degrees).
 * ============================================================================================
 */
public final class LaunchRoutePlanner {
    private LaunchRoutePlanner() {}

    /** {xMin, yMin, xMax, yMax} of each barrier, in inches. */
    public static final double[][] BARRIERS = {
            {47.0, 51.0, 50.0, 93.0},   // barrier on the left side of the red hive
            {95.5, 51.0, 98.5, 93.0},   // barrier on the right side of the blue hive
    };

    /** How far the robot's CENTER should stay from a barrier (half the robot's diagonal + margin). */
    public static double CLEARANCE = 11.5;

    /**
     * A robot that is ALREADY closer than CLEARANCE (e.g. parked under the hive) may still drive,
     * as long as it never gets any closer than it already is, and never closer than this
     * (half the robot's width + 1").
     */
    public static double MIN_CLEARANCE = 9.0;

    /** Waypoints beside the barriers, above and below. */
    public static final double[][] WAYPOINTS = {
            {32, 105}, {32, 38},     // left of the red barrier
            {113, 105}, {113, 38},   // right of the blue barrier
            {72, 105}, {72, 38},     // between the barriers, above and below
    };

    /** A planned route: no waypoint (direct), or one waypoint. */
    public static final class Route {
        public final boolean direct;
        public final double waypointX, waypointY;
        public final double length;

        Route(boolean direct, double wx, double wy, double length) {
            this.direct = direct;
            this.waypointX = wx;
            this.waypointY = wy;
            this.length = length;
        }

        @Override
        public String toString() {
            return direct ? String.format("direct (%.0f in)", length)
                    : String.format("via (%.0f, %.0f) (%.0f in)", waypointX, waypointY, length);
        }
    }

    /** Returns the shortest clear route from (fx, fy) to (tx, ty), or null if none is clear. */
    public static Route plan(double fx, double fy, double tx, double ty) {
        if (isClear(fx, fy, tx, ty, true)) {
            return new Route(true, 0, 0, Math.hypot(tx - fx, ty - fy));
        }
        Route best = null;
        for (double[] w : WAYPOINTS) {
            if (isClear(fx, fy, w[0], w[1], true) && isClear(w[0], w[1], tx, ty, false)) {
                double len = Math.hypot(w[0] - fx, w[1] - fy) + Math.hypot(tx - w[0], ty - w[1]);
                if (best == null || len < best.length) {
                    best = new Route(false, w[0], w[1], len);
                }
            }
        }
        return best;
    }

    /**
     * True if a straight line keeps the robot's center far enough from every barrier.
     * fromRobot = true for a segment that starts at the robot's current position.
     */
    public static boolean isClear(double x1, double y1, double x2, double y2, boolean fromRobot) {
        double limit = CLEARANCE;
        if (fromRobot) {
            // Never closer than we already are (minus a hair), never closer than MIN_CLEARANCE.
            limit = Math.max(MIN_CLEARANCE, Math.min(CLEARANCE, distanceToBarriers(x1, y1) - 0.25));
        }
        double length = Math.hypot(x2 - x1, y2 - y1);
        int samples = (int) Math.ceil(length / 0.5) + 1;  // check every half inch
        for (int i = 0; i <= samples; i++) {
            double t = (double) i / samples;
            double x = x1 + (x2 - x1) * t;
            double y = y1 + (y2 - y1) * t;
            if (distanceToBarriers(x, y) < limit) return false;
        }
        return true;
    }

    /** True if a robot centered at (x, y) is within CLEARANCE of any barrier. */
    public static boolean tooClose(double x, double y) {
        return distanceToBarriers(x, y) < CLEARANCE;
    }

    /** Distance from (x, y) to the nearest barrier, in inches (0 if inside one). */
    public static double distanceToBarriers(double x, double y) {
        double nearest = Double.MAX_VALUE;
        for (double[] b : BARRIERS) {
            double dx = Math.max(Math.max(b[0] - x, 0), x - b[2]);
            double dy = Math.max(Math.max(b[1] - y, 0), y - b[3]);
            nearest = Math.min(nearest, Math.hypot(dx, dy));
        }
        return nearest;
    }
}
