# QuestNav Robot Sim Example

Reference WPILib project showing how to integrate [QuestNav](https://questnav.gg) into a standard FRC robot. A differential-drive robot fuses QuestNav pose updates with wheel odometry through `DifferentialDrivePoseEstimator`, drives a generated trajectory in autonomous, and accepts Xbox input in teleop. Everything runs in the WPILib simulator out of the box.

## Stack

- WPILib / GradleRIO `2026.2.1`, Java 17
- `questnavlib` `2026-2.2.0` (`[vendordeps/questnavlib.json](vendordeps/questnavlib.json)`)
- AdvantageKit and WPILibNewCommands vendor deps included

## Layout


| File                                                                       | Purpose                                                 |
| -------------------------------------------------------------------------- | ------------------------------------------------------- |
| `[Main.java](src/main/java/frc/robot/Main.java)`                           | Standard WPILib entry point                             |
| `[Robot.java](src/main/java/frc/robot/Robot.java)`                         | `TimedRobot`: trajectory + Xbox teleop, owns subsystems |
| `[Drivetrain.java](src/main/java/frc/robot/Drivetrain.java)`               | Differential drive, sim, pose estimator, NT publishing  |
| `[QuestNavSubsystem.java](src/main/java/frc/robot/QuestNavSubsystem.java)` | QuestNav wrapper: callbacks, pose frames, vision fusion |


## QuestNav integration

All Quest-specific logic lives in `[QuestNavSubsystem.java](src/main/java/frc/robot/QuestNavSubsystem.java)`. The pieces a real robot project needs are below.

### 1. Mounting transform

Defines where the headset sits relative to robot center. Quest poses are converted to robot poses with `questPose.plus(ROBOT_TO_QUEST.inverse())`, and `resetPose` applies the inverse direction.

```33:36:src/main/java/frc/robot/QuestNavSubsystem.java
  private static final Transform3d ROBOT_TO_QUEST =
      new Transform3d(
          new Translation3d(0.0, 0.0, 0.5),
          new Rotation3d(0.0, 0.0, 0.0));
```

### 2. Vision standard deviations

Trust values fed to the pose estimator. Tighter than typical AprilTag vision because Quest tracking is dense and low-noise.

```38:42:src/main/java/frc/robot/QuestNavSubsystem.java
  private static final Matrix<N3, N1> QUESTNAV_STD_DEVS =
      VecBuilder.fill(
          0.02,       // X position trust (20mm)
          0.02,       // Y position trust (20mm)
          0.0872665); // Rotation trust (5 degrees)
```

### 3. Lifecycle callbacks

Hook connection, tracking, low-battery, and command-response events. The library invokes these from `commandPeriodic()`.

```73:88:src/main/java/frc/robot/QuestNavSubsystem.java
    m_questNav.onConnected(() ->
        System.out.println("Quest connected!"));
    m_questNav.onDisconnected(() ->
        DriverStation.reportWarning("Quest disconnected!", false));
    m_questNav.onTrackingAcquired(() ->
        System.out.println("Quest tracking acquired!"));
    m_questNav.onTrackingLost(() ->
        DriverStation.reportWarning("Quest tracking lost!", false));
    m_questNav.onLowBattery((int) BATTERY_LOW_PERCENT, level ->
        DriverStation.reportWarning("Quest battery low: " + level + "%", false));
    m_questNav.onCommandSuccess(response ->
        System.out.println("Pose reset succeeded: " + response.getCommandId()));
    m_questNav.onCommandFailure(response ->
        DriverStation.reportError(
            "Pose reset failed: " + response.getErrorMessage(), false));
```

### 4. Per-loop pose ingestion

Drain unread frames every robot loop, transform Quest -> robot, reject out-of-field readings, and feed accepted measurements to the pose estimator with `addVisionMeasurement`.

```108:137:src/main/java/frc/robot/QuestNavSubsystem.java
    // Process all unread pose frames
    PoseFrame[] frames = m_questNav.getAllUnreadPoseFrames();
    SmartDashboard.putNumber("QuestNav/UnreadFrames", frames.length);

    List<Pose3d> allPoses = new ArrayList<>();
    List<Pose3d> acceptedPoses = new ArrayList<>();
    List<Pose3d> rejectedPoses = new ArrayList<>();

    for (PoseFrame frame : frames) {
      Pose3d questPose = frame.questPose3d();
      Pose3d robotPose = questPose.plus(ROBOT_TO_QUEST.inverse());

      allPoses.add(robotPose);

      m_drivetrain.setQuestNavPose(robotPose.toPose2d());

      if (shouldReject(robotPose)) {
        rejectedPoses.add(robotPose);
        continue;
      }

      acceptedPoses.add(robotPose);

      if (frame.isTracking()) {
        m_drivetrain.addVisionMeasurement(
            robotPose.toPose2d(), frame.dataTimestamp(), QUESTNAV_STD_DEVS);
      }

      m_lastPoseTimestamp = frame.dataTimestamp();
    }
```

### 5. Pose seeding

`Robot.autonomousInit` resets both drivetrain odometry and the Quest origin so the headset's frame matches the field. Mirror this anywhere else odometry is reset (AprilTag relocalization, driver-station override, etc.).

```50:56:src/main/java/frc/robot/Robot.java
  @Override
  public void autonomousInit() {
    m_timer.restart();
    Pose2d initialPose = m_trajectory.getInitialPose();
    m_drive.resetOdometry(initialPose);
    m_questNav.resetPose(initialPose);
  }
```

## Running in simulation

Per the [QuestNav simulation docs](https://questnav.gg/docs/getting-started/simulation):

```bash
./gradlew simulateJava
```

The Sim GUI auto-opens (`wpi.sim.addGui().defaultEnabled = true`). Plug in an Xbox controller on port 0 — enable teleop to drive, or enable autonomous to run the trajectory from `(2, 2)` to `(6, 4)`. Without a real Quest on the network, `QuestNav/Connected` stays `false` and only wheel odometry feeds the pose estimator.

### Connecting a real Quest to the simulator

1. Put the Quest and your dev machine on the same network (Wi-Fi or both wired into the same switch).
2. Get your machine's IP:
  - **macOS:** `ipconfig getifaddr en0`
  - **Windows:** `ipconfig` → look for `IPv4 Address`
  - **Linux:** `hostname -I`
3. On the Quest, browse to `http://<Quest-IP>:5801` → **General** tab → set **Debug IP Override** to your dev machine's IP.
4. Run `./gradlew simulateJava` and confirm `QuestNav/Connected = true` in the Sim GUI's NetworkTables viewer or in AdvantageScope.

> Clear **Debug IP Override** before connecting the Quest to a real robot (and definitely before competition). With it set, the headset will keep trying to reach your dev machine instead of the roboRIO at `10.TE.AM.2`.

### Troubleshooting

- **Windows firewall** blocks the first connection. Allow `java.exe` through for both Private and Public networks (`Windows Security → Firewall & network protection → Allow an app through firewall`).
- **Port already in use** (`1735` / `5810`) usually means a previous `java` simulation process didn't exit. Kill it via Task Manager / `pkill java` and restart.

## Telemetry

NetworkTables topics published for AdvantageScope / Glass:


| Topic                         | Type       | Source                            |
| ----------------------------- | ---------- | --------------------------------- |
| `QuestNav/RobotPoses`         | `Pose3d[]` | All raw frames per loop           |
| `QuestNav/RobotPosesAccepted` | `Pose3d[]` | Frames passed to pose estimator   |
| `QuestNav/RobotPosesRejected` | `Pose3d[]` | Frames rejected (off-field)       |
| `QuestNav/LatestRobotPose`    | `Pose3d`   | Most recent frame                 |
| `Drivetrain/EstimatedPose`    | `Pose2d`   | Fused estimator output            |
| `Drivetrain/SimGroundTruth`   | `Pose2d`   | `DifferentialDrivetrainSim` truth |


`SmartDashboard/QuestNav/*` also exposes `Connected`, `Tracking`, `Latency`, `Battery%`, `TrackingLostCount`, `UnreadFrames`, and `TimeSinceLastPose`. The `Field` widget shows the fused estimate plus `QuestNav Pose` and `Sim Ground Truth` field objects — compare the two to gauge fusion quality.

## Deploying to a robot

1. Set your team number in [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json) (currently `9999`).
2. Update `ROBOT_TO_QUEST` to your actual headset mount.
3. Re-tune `QUESTNAV_STD_DEVS` to match measured noise on your robot.
4. `./gradlew deploy`.

## Adapting to your robot

- Swap `Drivetrain` for your own subsystem; only the `addVisionMeasurement(Pose2d, double, Matrix<N3,N1>)` and `setQuestNavPose(Pose2d)` hooks are required by `QuestNavSubsystem`.
- For swerve, replace `DifferentialDrivePoseEstimator` with `SwerveDrivePoseEstimator` — the QuestNav side is unchanged.

## License

WPILib BSD — see [`LICENSE.md`](https://github.com/wpilibsuite/allwpilib/blob/main/LICENSE.md).