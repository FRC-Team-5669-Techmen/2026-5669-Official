package frc.robot.feeding;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import frc.robot.aiming.ShotTable;

/** Regressions for the Dec 2 2026 code audit. Positive and negative controls in each. */
class AuditRegressionTest {

    @Test
    void targetDropIsNotABall() {
        ShotDetector d = new ShotDetector(60, 30, 0.6, 1000);
        double t = 0;
        for (int i = 0; i < 50; i++, t += 0.02) d.update(t, 4000, 4000);
        // Target drops to 3000; the wheel slows 4000 -> 3000 over 1 s with no ball.
        int counted = 0;
        for (int i = 0; i <= 50; i++, t += 0.02) if (d.update(t, 4000 - 20 * i, 3000)) counted++;
        assertEquals(0, counted, "slowing to a lower target counted as balls");
        // Positive control: a real ball at the new speed still counts.
        for (int i = 0; i < 10; i++, t += 0.02) d.update(t, 3000, 3000);
        assertTrue(d.update(t, 2900, 3000), "a real ball at 3000 RPM was missed");
        assertEquals(1, d.shots());
    }

    @Test
    void withoutTargetTheOldBehaviorStillCountsTheDrop() {
        // Documents what the target overload prevents: the 2-argument form counts this slowdown.
        ShotDetector d = new ShotDetector(60, 30, 0.6, 1000);
        double t = 0;
        for (int i = 0; i < 50; i++, t += 0.02) d.update(t, 4000);
        int counted = 0;
        for (int i = 0; i <= 50; i++, t += 0.02) if (d.update(t, 4000 - 20 * i)) counted++;
        assertTrue(counted >= 1);
    }

    @Test
    void targetAboveWhatTheWheelHoldsStillCounts() {
        // Target 5400, wheel can only hold 4700: the cap must not hide balls.
        ShotDetector d = new ShotDetector(60, 30, 0.6, 1000);
        double t = 0;
        for (int i = 0; i < 50; i++, t += 0.02) d.update(t, 4700, 5400);
        assertTrue(d.update(t, 4600, 5400));
    }

    @Test
    void emptyShotTableAnswersNaNNotACrash() {
        ShotTable empty = new ShotTable();
        assertTrue(Double.isNaN(empty.rpm(2.0)));
        assertTrue(Double.isNaN(empty.hood(2.0)));
        assertTrue(Double.isNaN(empty.timeOfFlight(2.0)));
        ShotTable d = ShotTable.defaults();
        assertFalse(Double.isNaN(d.rpm(2.0)));
        assertTrue(d.rpm(2.0) > 0);
    }
}
