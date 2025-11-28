package frc.robot.subsystems.Turret.Flywheel;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.FlywheelConstants;

public class FlywheelIOSim implements FlywheelIO {
  private DCMotorSim m_topSim;
  private DCMotorSim m_bottomSim;
  private PIDController m_controller = new PIDController(0, 0, 0);

  private double m_voltage = 0.0;

  public FlywheelIOSim() {
    var turretPlant =
        LinearSystemId.createDCMotorSystem(
            FlywheelConstants.kSimGearbox,
            FlywheelConstants.kSimMOI,
            FlywheelConstants.kSimGearing);

    m_topSim = new DCMotorSim(turretPlant, FlywheelConstants.kSimGearbox);
    m_bottomSim = new DCMotorSim(turretPlant, FlywheelConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(FlywheelInputs inputs) {
    m_topSim.setInputVoltage(m_voltage);
    m_bottomSim.setInputVoltage(m_voltage);
    m_topSim.update(0.02);
    m_bottomSim.update(0.02);

    inputs.topVelocityRPS = m_topSim.getAngularVelocityRPM() / 60;
    inputs.topAccelerationRPSSq =
        edu.wpi.first.math.util.Units.radiansToRotations(
            m_topSim.getAngularAccelerationRadPerSecSq());
    inputs.topCurrent = m_topSim.getCurrentDrawAmps();
    inputs.topVoltage = m_voltage;
    inputs.topStatorCurrent = 0.0;
    inputs.topTemperature = 0.0;

    inputs.bottomVelocityRPS = m_bottomSim.getAngularVelocityRPM() / 60;
    inputs.bottomAccelerationRPSSq =
        edu.wpi.first.math.util.Units.radiansToRotations(
            m_bottomSim.getAngularAccelerationRadPerSecSq());
    inputs.bottomCurrent = m_bottomSim.getCurrentDrawAmps();
    inputs.bottomVoltage = m_voltage;
    inputs.bottomStatorCurrent = 0.0;
    inputs.bottomTemperature = 0.0;
  }

  @Override
  public void runFlywheel(double speed) {
    setVoltage(speed);
    m_controller.setSetpoint(speed);
    m_bottomSim.setInputVoltage(speed);
  }

  @Override
  public void stopFlywheel() {
    setVoltage(0);
    m_topSim.setInputVoltage(0);
    m_bottomSim.setInputVoltage(0);
  }

  @Override
  public void setVoltage(double voltage) {
    m_voltage = voltage;
  }

  @Override
  public void setPIDFF(double P, double I, double D, double FF) {
    m_controller.setPID(P, I, D);
  }
}
