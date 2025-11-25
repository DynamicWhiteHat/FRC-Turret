package frc.robot;

import frc.robot.subsystems.Turret.Shooter;
import frc.robot.subsystems.Turret.Shooter.ShooterProfiles;
import frc.robot.util.SubsystemProfiles;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

public class RobotState {
  private static RobotState m_instance;
  private Shooter m_shooter;

  public enum RobotAction {
    kAutoDefault,
    kShooting,
    kTeleopDefault
  }

  private SubsystemProfiles<RobotAction> m_profiles;

  private RobotState(Shooter m_shooter) {
    this.m_shooter = m_shooter;
    Map<RobotAction, Runnable> periodicHash = new HashMap<>();
    periodicHash.put(RobotAction.kTeleopDefault, () -> {});
    periodicHash.put(RobotAction.kAutoDefault, () -> {});
    periodicHash.put(RobotAction.kShooting, () -> {});
    m_profiles = new SubsystemProfiles<>(periodicHash, RobotAction.kTeleopDefault);
  }

  public void updateRobotAction(RobotAction newAction) {
    ShooterProfiles newShooterProfiles = ShooterProfiles.kIdle;
    switch (newAction) {
      case kAutoDefault:
        newShooterProfiles = ShooterProfiles.kIdle;
        m_profiles.setCurrentProfile(RobotAction.kAutoDefault);
        break;
      case kShooting:
        newShooterProfiles = ShooterProfiles.kShooting;
        m_profiles.setCurrentProfile(RobotAction.kShooting);
        break;
      case kTeleopDefault:
        newShooterProfiles = ShooterProfiles.kIdle;
        m_profiles.setCurrentProfile(RobotAction.kTeleopDefault);
        break;
    }

    if (m_shooter.getState() != newShooterProfiles) {
      m_shooter.updateState(newShooterProfiles);
    }
  }

  public void onEnable() {
    setDefaultAction();
  }

  public void setDefaultAction() {
    if (edu.wpi.first.wpilibj.RobotState.isAutonomous()) {
      updateRobotAction(RobotAction.kAutoDefault);
    } else {
      updateRobotAction(RobotAction.kTeleopDefault);
    }
  }

  public void setCurrentAction(RobotAction action) {
    m_profiles.setCurrentProfile(action);
  }

  public RobotAction getCurrentAction() {
    return m_profiles.getCurrentProfile();
  }

  public static RobotState getInstance() {
    return m_instance;
  }

  public static RobotState startInstance(Shooter shooter) {
    if (m_instance == null) {
      m_instance = new RobotState(shooter);
    }
    return m_instance;
  }

  public void updateRobotState() {
    m_profiles.getPeriodicFunction().run();
    Logger.recordOutput("RobotAction", m_profiles.getCurrentProfile());
    Logger.recordOutput("ShooterAction", m_shooter.getState());
  }
}
