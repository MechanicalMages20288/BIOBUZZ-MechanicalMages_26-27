package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.teamcode.Java.Shooter.RapidFireBoost;

/*
 * RAPID FIRE teleop (RedRapidFire / BlueRapidFire). Same controls and features as TeleopLM3, except:
 *   - The transfer runs at full power for the whole volley. It never waits between balls.
 *   - The wheel starts a little fast, and learns how much from every volley (RapidFireBoost).
 * As in LM3, the flywheel motor is at full power through the whole volley (FlywheelController.FEED_FULL_UNTIL).
 * If the balls slow the wheel more than full power can win back between them, the last ones still
 * land short: the telemetry line "Rapid fire" shows it. Then use TeleopLM3, which waits.
 */
@Config
public abstract class RapidFireTeleop extends TeleopLM3 {

    // Feeds at least this long after A, then stops once no ball has hit for AUTO_QUIET_SECONDS.
    public static double RAPID_MIN_SECONDS = 1.0;

    final RapidFireBoost boost = new RapidFireBoost();
    private boolean wasFeeding = false;

    @Override
    protected int flywheelTarget() {
        int target = super.flywheelTarget();
        // While feeding it's frozen, with the boost already in it.
        return feeder.feeding() || target <= 0 ? target : target + (int) Math.round(boost.boost());
    }

    @Override
    boolean pushNow() {
        return feeder.feeding();
    }

    @Override
    double autoMinSeconds() {
        return RAPID_MIN_SECONDS;
    }

    @Override
    void launch() {
        super.launch();
        boolean feeding = feeder.feeding();
        if (feeding && !wasFeeding) {
            boost.start(feeder.target() - boost.boost(), actual);
        } else if (feeding) {
            boost.update(actual);
        } else if (wasFeeding) {
            boost.finish();
        }
        wasFeeding = feeding;
    }

    @Override
    protected void extraTelemetry() {
        super.extraTelemetry();
        telemetry.addData("Rapid fire", "boost %+.0f, last balls off by %s", boost.boost(), boost.lastVolley());
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Rapid fire boost", boost.boost());
    }
}
