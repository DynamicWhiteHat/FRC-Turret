package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;

public class Constants {

  public static final boolean kUseBaseRefreshManager = true;

  public static final Mode kRealMode = Mode.REAL;
  public static final Mode kSimMode = Mode.SIM;
  public static final Mode kCurrentMode = RobotBase.isReal() ? kRealMode : kSimMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running on the proto board */
    PROTO,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class Ports {
    public static final int kDriverControllerPort = 0;
  }

  public static final class TurretConstants {
    public static final int kTargetingMotorPort = 0;

    public static final double kP = 1;
    public static final double kI = 1;
    public static final double kD = 1;
    public static final double skP = 1;
    public static final double skI = 1;
    public static final double skD = 1;
    public static final double kTurretGearRatio = 1;
    public static final double kVoltage = 1;

    public static final Rotation2d kMaxAngle = Rotation2d.fromDegrees(1);
    public static final Rotation2d kMinAngle = Rotation2d.fromDegrees(19);
    public static final double kFeedForward = 1;
    // SIM
    public static final DCMotor kSimGearbox = DCMotor.getKrakenX60(1);
    public static final double kSimMOI = 2.0;
    public static final double kSimGearing = 2.0;
  }

  public static final class FlywheelConstants {
    public static final int kTopMotorPort = 1;
    public static final int kBottomMotorPort = 2;
    public static final double kFlywheelGearRatio = 1;

    public static final double kP = 1;
    public static final double kI = 1;
    public static final double kD = 1;
    public static final double skP = 1;
    public static final double skI = 1;
    public static final double skD = 1;
    public static final double kFeedForward = 1;

    // SIM
    public static final DCMotor kSimGearbox = DCMotor.getKrakenX60(1);
    public static final double kSimMOI = 2.0;
    public static final double kSimGearing = 2.0;
  }

  public static final class CurrentLimitConstants {
    public static final int kFlywheelDefaultSupplyLimit = 1;
    public static final int kFlywheelDefaultStatorLimit = 2;
    public static final double kTurretDefaultSupplyLimit = 1;
    public static final double kTurretDefaultStatorLimit = 1;
  }
}
