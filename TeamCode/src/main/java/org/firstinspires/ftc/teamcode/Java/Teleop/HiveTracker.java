package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;
import java.util.List;

/*
 * Remembers where the raised cell's OPENING is, for the LM3 teleop. Pure math, so it can be simulated.
 *
 * Each cell has 4 tags in a row, 2.75 and 6.5 in to each side of its middle. Averaging whichever
 * tags are in view moves the aim point sideways when some are hidden (3 to 9 deg at 40 in). Here
 * every tag alone says where the middle of the opening is, because we know where that tag sits.
 *
 * The opening is stored in ODOMETRY coordinates and blended over many camera frames. So the aim
 * keeps working while the robot moves, between frames, and when a ball blocks the camera.
 *
 * Tag layout: fmap of the BIOBUZZ field (x offsets), game manual 9.6 (opening).
 */
@Config
public class HiveTracker {

    // The middle of the opening is this much farther out from the hive's pivot than the tags.
    public static double OPENING_OUT_IN = 2.9;
    public static double OPENING_WIDTH_IN = 20, BALL_RADIUS_IN = 1.4;
    // Kept clear on each side of the opening when working out the hit window.
    public static double WINDOW_MARGIN_IN = 5;
    public static double WINDOW_MIN_DEG = 1.5, WINDOW_MAX_DEG = 3;

    // Tags of one frame that disagree more than this: use their plain average (the old way).
    public static double MAX_SPREAD_IN = 4;
    // A frame this far from the stored spot is ignored, unless this many in a row say the same.
    public static double JUMP_IN = 8;
    public static int JUMP_FRAMES = 3;
    // The tags dropping this much means the hive is tipping.
    public static double TIP_DROP_IN = 5;

    // One tag: s = inches straight behind the robot center, r = to the shooter's right, up = height.
    public static class Tag {
        final int id;
        final double s, r, up;

        public Tag(int id, double s, double r, double up) {
            this.id = id;
            this.s = s;
            this.r = r;
            this.up = up;
        }
    }

    private int cell = -1; // 0 red far, 1 red audience, 2 blue audience, 3 blue far
    private double x, y;   // opening, odometry coordinates
    private double variance, height;
    private double lastTime = Double.NaN;
    private double turnedBy = 0; // field heading minus odometry heading
    private int jumps = 0, otherCellFrames = 0, lowFrames = 0;
    private double tipTime = -10;
    private int tagCount = 0;
    private boolean geometryUsed = false;

    // Tags 30-33 red far, 34-37 red audience, 38-41 blue audience, 42-45 blue far.
    static int cellOf(int id) {
        return id >= 30 && id <= 45 ? (id - 30) / 4 : -1;
    }

    // Field x of a tag from the middle of its row (+x is toward the blue wall).
    static double tagOffsetX(int id) {
        double[] along = {-6.5, -2.75, 2.75, 6.5};
        double v = along[(id - 30) % 4];
        return farCell(cellOf(id)) ? -v : v;
    }

    private static boolean farCell(int c) {
        return c == 0 || c == 3;
    }

    /*
     * One new camera frame. robot = {x, y, heading} from the odometry when the picture was TAKEN.
     * fieldTurn = field heading minus odometry heading.
     */
    public void addFrame(List<Tag> tags, double[] robot, double fieldTurn, double time) {
        int[] count = new int[4];
        for (Tag t : tags) {
            if (cellOf(t.id) >= 0) count[cellOf(t.id)]++;
        }
        int seen = -1;
        for (int c = 0; c < 4; c++) {
            if (count[c] > 0 && (seen < 0 || count[c] > count[seen]
                    || (count[c] == count[seen] && c == cell))) seen = c;
        }
        if (seen < 0) {
            return;
        }
        // The other cell showed up (the hive tipped): believe it after a few frames, not one.
        if (cell >= 0 && seen != cell && time - lastTime < 0.5 && ++otherCellFrames < JUMP_FRAMES) {
            return;
        }
        otherCellFrames = 0;
        turnedBy = fieldTurn;

        double out = farCell(seen) ? OPENING_OUT_IN : -OPENING_OUT_IN; // +y is the far side
        double backX = Math.cos(robot[2] + Math.PI), backY = Math.sin(robot[2] + Math.PI);
        double cos = Math.cos(-fieldTurn), sin = Math.sin(-fieldTurn);
        List<double[]> guesses = new ArrayList<>();
        double plainX = 0, plainY = 0, up = 0;
        for (Tag t : tags) {
            if (cellOf(t.id) != seen) continue;
            // Behind the robot; the shooter's right is 90 deg clockwise from straight back.
            double tx = robot[0] + t.s * backX + t.r * backY;
            double ty = robot[1] + t.s * backY - t.r * backX;
            double dx = -tagOffsetX(t.id);
            guesses.add(new double[]{tx + cos * dx - sin * out, ty + sin * dx + cos * out});
            plainX += tx - sin * out;
            plainY += ty + cos * out;
            up += t.up;
        }
        int n = guesses.size();
        up /= n;
        double gx = 0, gy = 0;
        for (double[] g : guesses) {
            gx += g[0] / n;
            gy += g[1] / n;
        }
        geometryUsed = true;
        for (double[] g : guesses) {
            if (Math.hypot(g[0] - gx, g[1] - gy) > MAX_SPREAD_IN) geometryUsed = false;
        }
        if (!geometryUsed) {
            gx = plainX / n;
            gy = plainY / n;
        }

        double range = Math.hypot(gx - robot[0], gy - robot[1]);
        double noise = Math.pow(0.5 + 0.02 * range, 2) / n; // in^2: far or few tags = less trusted
        if (seen != cell || Double.isNaN(lastTime) || time - lastTime > 3) {
            reset(seen, gx, gy, up, noise);
        } else {
            watchForTip(up, time);
            if (Math.hypot(gx - x, gy - y) > JUMP_IN) {
                if (++jumps < JUMP_FRAMES) return;
                reset(seen, gx, gy, up, noise);
            } else {
                jumps = 0;
                variance += 0.5 * Math.max(0, time - lastTime) + 0.02; // odometry drifts a little
                double trust = variance / (variance + noise);
                x += trust * (gx - x);
                y += trust * (gy - y);
                variance *= 1 - trust;
            }
        }
        tagCount = n;
        lastTime = time;
    }

    private void reset(int newCell, double nx, double ny, double up, double noise) {
        cell = newCell;
        x = nx;
        y = ny;
        height = up;
        variance = noise;
        jumps = lowFrames = 0;
    }

    private void watchForTip(double up, double time) {
        if (up < height - TIP_DROP_IN) {
            if (++lowFrames == 2) tipTime = time;
        } else {
            lowFrames = 0;
            height += 0.05 * (up - height);
        }
    }

    // Seconds since the tags were last used.
    public double age(double now) {
        return Double.isNaN(lastTime) ? Double.POSITIVE_INFINITY : now - lastTime;
    }

    public boolean tipping(double now) {
        return now - tipTime < 1.0;
    }

    public boolean everSeen() {
        return cell >= 0;
    }

    // Good to aim by: seen in the last maxAge seconds, and it wasn't tipping when it was last seen.
    public boolean usable(double now, double maxAge) {
        return cell >= 0 && age(now) <= maxAge && !(lastTime - tipTime < 0.3);
    }

    // Robot center to the opening, now.
    public double distance(double[] robot) {
        return Math.hypot(x - robot[0], y - robot[1]);
    }

    // Robot center to the middle of the TAGS. The flywheel speeds were tuned with this distance.
    public double tagDistance(double[] robot) {
        double out = farCell(cell) ? OPENING_OUT_IN : -OPENING_OUT_IN;
        double tagX = x - Math.sin(turnedBy) * out, tagY = y - Math.cos(turnedBy) * out;
        return Math.hypot(tagX - robot[0], tagY - robot[1]);
    }

    // Odometry direction from the robot to the opening.
    public double direction(double[] robot) {
        return Math.atan2(y - robot[1], x - robot[0]);
    }

    // How fast that direction changes while the robot drives at (vx, vy).
    public double directionRate(double[] robot, double vx, double vy) {
        double dx = x - robot[0], dy = y - robot[1];
        return (dy * vx - dx * vy) / Math.max(100, dx * dx + dy * dy);
    }

    // How far to the side of the opening the robot is: 0 = straight in front, 90 = edge-on.
    public double sideAngle(double[] robot) {
        double field = direction(robot) + turnedBy;
        double into = farCell(cell) ? -Math.sin(field) : Math.sin(field);
        return Math.acos(Math.max(-1, Math.min(1, into)));
    }

    // Aim error (radians) that should still go in from here.
    public double hitWindow(double[] robot) {
        double half = OPENING_WIDTH_IN / 2 * Math.cos(sideAngle(robot)) - BALL_RADIUS_IN - WINDOW_MARGIN_IN;
        double window = Math.atan2(Math.max(0, half), distance(robot));
        return Math.max(Math.toRadians(WINDOW_MIN_DEG), Math.min(Math.toRadians(WINDOW_MAX_DEG), window));
    }

    public String status() {
        return cell < 0 ? "no hive seen yet" : String.format("%s, %d tag%s%s",
                farCell(cell) ? "far-side cell" : "audience-side cell", tagCount, tagCount == 1 ? "" : "s",
                geometryUsed ? "" : " (tags disagree: plain average)");
    }
}
