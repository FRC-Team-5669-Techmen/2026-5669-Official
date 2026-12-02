# Code audit, Dec 2 2026

A read of every subsystem, command, binding and pure-logic class, looking for bugs, unsafe current
limits, scheduling problems and missing tests.

## Checked and clean

- Every control request to a Talon without Phoenix Pro has FOC off (only 16, 17 and 22 have Pro).
- The intake follower (Talon 21) only ever gets its `Follower` request.
- Config calls inside `periodic()` use a 0 s timeout, so they never stall the loop.
- Every controller binding is teleop-only, so no button can cancel an auto.
- No command is composed twice or both composed and scheduled.
- Current limits: drive 70 A stator / 40 A supply, shooter 120 / 60, spindexer 80 / 40, uptake
  80 / 40, hood 30 / 40, turret 30 stator, pivot 40 stator, elevator 40 stator, roller 60 stator.
  Motors without a supply limit keep Phoenix 6's default 70 A supply limit.

## Fixed in this commit

1. **Intake roller restarting by itself.** `IntakeRollerSubsystem.stop()` skipped the stop while
   Talon 22 looked off the bus. Phoenix keeps re-sending the last request, so a roller left at 12 V
   started again when the flaky Talon reconnected. `stop()` now always sends neutral.
2. **Intake roller not starting.** The trigger commands sent 12 V once (`startEnd`). If Talon 22 was
   off the bus at that moment the roller stayed off for the whole hold. Now `runEnd`, re-sent every loop.
3. **False ball counts.** `ShotDetector` counted a ball whenever the shooter TARGET dropped (the
   score table is not monotonic: 2.46 m wants 3250 RPM, 3.13 m wants 2900). That reset the agitation
   ladder and could hide an empty hopper. The Agitator now passes the target and the peak is capped
   at it.
4. **Hood driven into its hard stop by a typo.** A saved "Hood Top Limit (rot)" above
   `kTopPosition + 0.3` is now ignored (it was any value above 1.0).
5. **Turret far end from a typo.** A saved "Turret End Position (rot)" outside
   `kMinEndPosition` to `kEndPosition + 4` is now ignored.
6. **Empty shot table crashed.** `ShotTable.rpm/hood/timeOfFlight` on an empty table now return NaN.
7. **Bench shooter tests** reused the last shot's recovery-boost feedforward; now 0.
8. **Operator Y while tuning** ended vacuum or dump mode; it now only records the shot point.

## Tests added

- `feeding/AuditRegressionTest`: target drop is not a ball (and the positive controls), empty table.
- `RobotSimTest`: boots the whole robot in simulation, checks every named command an auto uses is
  registered, loads every auto, and runs each auto and a short auto-then-teleop.

## Found, not changed (needs the team's call)

- **Auto delay lets the driver's sticks move the robot.** During the "Auto Delay" wait (and after
  an auto that ends early) the drive default command reads the sticks while auto is enabled.
  Suggested fix: the drive default returns idle while `DriverStation.isAutonomousEnabled()`.
- **Dashboard buttons cancel the auto.** "Zero Turret", "Zero Hood", "Test: Turret Sweep",
  "Test: Battery Load" and the drive tests require subsystems every auto holds. Pressed during
  auto, they end the auto.
- **Vacuum mode runs the roller at 12 V while firing.** The auto roller manager steps aside while
  firing because 12 V packs the hopper and jams the inlet; vacuum does not, and the Agitator then
  never gets its 5 V assist.
- **"Hanging" can trip on the floor.** Raise the elevator past 5 rot, lower it 10 rot to line up,
  and the code believes the robot is hanging: vision fixes stop and score shots use the CLIMB table.
- **Record Shot Point** does not check that the position is known and does not clamp the typed
  RPM, hood and flight time.
- **Camera height and pitch** typed on the dashboard have no limits (meters typed into the inches
  field breaks every vision pose).
- **Test: Turret Sweep** still runs while the turret is LOCKED and reports a meaningless result.
- **Docs drift:** CLAUDE.md says the Agro autos were deleted, but four Agro files and
  "Left/Right One Pass" are still in `src/main/deploy/pathplanner/autos/`.
