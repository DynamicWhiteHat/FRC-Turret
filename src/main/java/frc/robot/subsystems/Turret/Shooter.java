package frc.robot.subsystems.Turret;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FlywheelConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.subsystems.Turret.Flywheel.FlywheelIO;
import frc.robot.subsystems.Turret.Flywheel.FlywheelInputsAutoLogged;
import frc.robot.subsystems.Turret.Turret.TurretIO;
import frc.robot.subsystems.Turret.Turret.TurretInputsAutoLogged;
import frc.robot.util.SubsystemProfiles;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private TurretIO m_turretIO;
  private FlywheelIO m_flywheelIO;
  private double m_desiredAngle;
  private final TurretInputsAutoLogged m_TurretInputs = new TurretInputsAutoLogged();
  private final FlywheelInputsAutoLogged m_FlywheelInputs = new FlywheelInputsAutoLogged();

  public static enum ShooterProfiles {
    kHoming,
    kSetting,
    kShooting,
    kIdle
  }

  private SubsystemProfiles<ShooterProfiles> m_profiles;

  public Shooter(TurretIO turretIO, FlywheelIO flywheelIO) {
    m_turretIO = turretIO;
    m_flywheelIO = flywheelIO;
    Map<ShooterProfiles, Runnable> periodicHash = new HashMap<>();
    periodicHash.put(ShooterProfiles.kHoming, this::homingPeriodic);
    periodicHash.put(ShooterProfiles.kSetting, this::settingPeriodic);
    periodicHash.put(ShooterProfiles.kShooting, this::shootingPeriodic);
    periodicHash.put(ShooterProfiles.kIdle, this::idlePeriodic);
    m_profiles = new SubsystemProfiles<>(periodicHash, ShooterProfiles.kHoming);

    if (RobotBase.isReal()) {
      m_turretIO.setPIDFF(
          TurretConstants.kP, TurretConstants.kI, TurretConstants.kD, TurretConstants.kFeedForward);
      m_flywheelIO.setPIDFF(
          FlywheelConstants.kP,
          FlywheelConstants.kI,
          FlywheelConstants.kD,
          FlywheelConstants.kFeedForward);
    } else if (RobotBase.isSimulation()) {
      m_turretIO.setPIDFF(
          TurretConstants.skP,
          TurretConstants.skI,
          TurretConstants.skD,
          TurretConstants.kFeedForward);
      m_flywheelIO.setPIDFF(
          FlywheelConstants.skP,
          FlywheelConstants.skI,
          FlywheelConstants.skD,
          FlywheelConstants.kFeedForward);
    }
    updateState(ShooterProfiles.kSetting);
  }

  public ShooterProfiles getState() {
    return m_profiles.getCurrentProfile();
  }

  @Override
  public void periodic() {
    m_turretIO.updateInputs(m_TurretInputs);
    m_flywheelIO.updateInputs(m_FlywheelInputs);
    Logger.processInputs("Turret/Base", m_TurretInputs);
    Logger.processInputs("Flywheel/Base", m_FlywheelInputs);
    Logger.recordOutput("Shooter/state", getState());
    m_profiles.getPeriodicFunctionTimed().run();
  }

  public void updateState(ShooterProfiles state) {
    m_profiles.setCurrentProfile(state);
  }

  public void homingPeriodic() {
    if (!(m_TurretInputs.velocityRPS <= 0.1)) {
      m_turretIO.setVoltage(TurretConstants.kVoltage);
    } else {
      m_turretIO.resetEncoder();
      updateState(ShooterProfiles.kSetting);
    }
  }

  public void shootingPeriodic() {
    Logger.recordOutput("shooterdoingstuff", true);
    m_flywheelIO.runFlywheel(2);
  }

  public void idlePeriodic() {
    Logger.recordOutput("shooterdoingstuff", false);
    m_flywheelIO.stopFlywheel();
  }

  public void settingPeriodic() {
    m_turretIO.setAngle(Rotation2d.fromDegrees(m_desiredAngle));
  }
}
