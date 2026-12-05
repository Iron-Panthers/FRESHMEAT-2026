// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final double PERIODIC_LOOP_SEC = 0.02;

  public static final Pose3d MECHANISM_ROOT_POSE = Pose3d.kZero;

  public static final boolean REPLAY = false;

  /**
   * Master switch for the Autotuner dashboard (see Autotuner/ at the repo root). Off by default -
   * flip true only for a deliberate tuning session. While true, the dashboard's web server starts
   * and the bridge will register/drive mechanisms the dashboard asks for, but only while the robot
   * is enabled in Teleop (not Test - Test mode has a confirmed CAN-communication bug for
   * dynamically-constructed devices in this project's simulation environment; see
   * Autotuner/README.md's "Known limitation" section). While false, none of this costs anything -
   * the web server doesn't even start.
   */
  public static final boolean AUTOTUNER_TUNING_MODE = true; // TEMP: testing via sim, set back to false when done

  @SuppressWarnings("unused")
  public static RobotType ROBOT_TYPE =
      (RobotBase.isReal() || REPLAY) ? RobotType.COMP : RobotType.SIM;

  /* running mode of robot */
  public static Mode getRobotMode() {
    return switch (ROBOT_TYPE) {
      case COMP, VISION -> REPLAY ? Mode.REPLAY : Mode.REAL;
      case SIM -> Mode.SIM;
    };
  }

  /* iteration of robot */
  public static RobotType getRobotType() {
    return ROBOT_TYPE;
  }

  public enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  /* */
  public enum RobotType {
    COMP,
    SIM,
    VISION;
  }
}
