package frc.robot;

import frc.robot.subsystems.Turret.Shooter;
import frc.robot.subsystems.Turret.Shooter.ShooterProfiles;
import frc.robot.util.SubsystemProfiles;
import java.util.HashMap;
import java.util.Map;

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
    m_profiles = new SubsystemProfiles<>(periodicHash, RobotAction.kTeleopDefault);
  }

  public void updateRobotAction(RobotAction newAction) {
    ShooterProfiles newShooterProfiles = ShooterProfiles.kIdle;
    switch (newAction) {
      case kAutoDefault:
        newShooterProfiles = ShooterProfiles.kIdle;
        break;
      case kShooting:
        newShooterProfiles = ShooterProfiles.kShooting;
        break;
      case kTeleopDefault:
        newShooterProfiles = ShooterProfiles.kIdle;
        break;
    }

    if (m_shooter.getState() != newShooterProfiles) {
      m_shooter.setState(newShooterProfiles);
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
}
