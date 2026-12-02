package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.junit.jupiter.api.Timeout;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Boots the WHOLE robot in simulation (audit Dec 2 2026) and walks it through disabled, every
 * auto, and teleop the way a match does. Catches what the pure tests cannot: a command composed
 * twice (WPILib throws at schedule time), a named command an auto uses but Marcos never
 * registered (PathPlanner silently runs nothing), an .auto that names a deleted path, or any
 * exception thrown by a subsystem's periodic(). CTRE devices run in their simulation mode.
 *
 * One Robot instance for the whole class: subsystems claim CAN ids and NetworkTables keys,
 * so a second instance in the same JVM would collide.
 */
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
@Timeout(value = 120, threadMode = Timeout.ThreadMode.SEPARATE_THREAD)
class RobotSimTest {
    private static Robot robot;
    private static final double kDt = 0.02;

    @BeforeAll
    static void boot() {
        assertTrue(HAL.initialize(500, 0), "HAL did not start");
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        robot = new Robot();
    }

    @AfterAll
    static void shutdown() {
        CommandScheduler.getInstance().cancelAll();
    }

    /** One 20 ms loop, the way TimedRobot runs it. */
    private static void loop(Runnable modePeriodic) {
        DriverStationSim.notifyNewData();
        robot.robotPeriodic();
        modePeriodic.run();
        robot.simulationPeriodic();
        try { Thread.sleep(2); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    private static void disabledFor(double seconds) {
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        robot.disabledInit();
        for (int i = 0; i < seconds / kDt; i++) loop(robot::disabledPeriodic);
        robot.disabledExit();
    }

    // ------------------------------------------------------------------ autos on disk

    private static File pathplannerDir() {
        return new File(Filesystem.getDeployDirectory(), "pathplanner");
    }

    private static List<String> autoNames() {
        List<String> names = new ArrayList<>();
        File[] files = new File(pathplannerDir(), "autos").listFiles((d, n) -> n.endsWith(".auto"));
        if (files != null) for (File f : files) names.add(f.getName().replace(".auto", ""));
        names.sort(null);
        return names;
    }

    /** Every "type": "named" command name in a file, plus every event marker's command name. */
    private static Set<String> namedCommandsIn(File f) throws Exception {
        String json = Files.readString(f.toPath());
        Set<String> out = new TreeSet<>();
        Matcher m = Pattern.compile("\"type\"\\s*:\\s*\"named\"\\s*,\\s*\"data\"\\s*:\\s*\\{\\s*\"name\"\\s*:\\s*\"([^\"]+)\"")
            .matcher(json);
        while (m.find()) out.add(m.group(1));
        return out;
    }

    @Test
    @Order(1)
    void bootsAndIdlesWhileDisabled() {
        disabledFor(1.0);
    }

    @Test
    @Order(2)
    void everyNamedCommandAnAutoUsesIsRegistered() throws Exception {
        Set<String> missing = new TreeSet<>();
        int seen = 0;
        for (String dir : new String[] {"autos", "paths"}) {
            File[] files = new File(pathplannerDir(), dir).listFiles();
            assertTrue(files != null && files.length > 0, "no " + dir + " in the deploy folder");
            for (File f : files) {
                for (String name : namedCommandsIn(f)) {
                    seen++;
                    if (!NamedCommands.hasCommand(name)) missing.add(name + " (" + f.getName() + ")");
                }
            }
        }
        assertTrue(seen > 0, "parsed no named commands at all: the pattern no longer matches the files");
        assertTrue(missing.isEmpty(), "named commands used by autos but never registered in Marcos: " + missing);
    }

    @Test
    @Order(3)
    void everyAutoLoads() {
        List<String> names = autoNames();
        assertFalse(names.isEmpty(), "no autos found");
        List<String> broken = new ArrayList<>();
        for (String name : names) {
            try {
                new PathPlannerAuto(name);
            } catch (Exception e) {
                broken.add(name + ": " + e.getMessage());
            }
        }
        assertTrue(broken.isEmpty(), "autos that fail to load: " + broken);
    }

    @Test
    @Order(4)
    void autoThenTeleopRunsWithoutErrors() {
        // Default auto ("Shoot Preload (stay put)"): auto, then teleop, like a real match.
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        robot.autonomousInit();
        for (int i = 0; i < 3.0 / kDt; i++) loop(robot::autonomousPeriodic);
        robot.autonomousExit();

        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        robot.teleopInit();
        for (int i = 0; i < 3.0 / kDt; i++) loop(robot::teleopPeriodic);
        robot.teleopExit();

        disabledFor(0.5);
    }

    @Test
    @Order(5)
    void everyAutoCanBeScheduledAndRunsAFewSeconds() {
        // Running each auto for real catches "already composed" and requirement exceptions that
        // only appear when the scheduler takes the command, not when it is built.
        List<String> failed = new ArrayList<>();
        for (String name : autoNames()) {
            DriverStationSim.setAutonomous(true);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            try {
                var auto = new PathPlannerAuto(name);
                CommandScheduler.getInstance().schedule(auto);
                for (int i = 0; i < 1.0 / kDt; i++) loop(robot::autonomousPeriodic);
                CommandScheduler.getInstance().cancel(auto);
            } catch (Exception e) {
                failed.add(name + ": " + e);
            }
            disabledFor(0.1);
        }
        assertEquals(List.of(), failed, "autos that threw while running");
    }
}
