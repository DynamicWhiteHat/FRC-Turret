package frc.robot.subsystems.Turret.Turret;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.TurretConstants;

public class TurretIOSim implements TurretIO {
  private DCMotorSim m_sim;
  private PIDController m_controller = new PIDController(0, 0, 0);

  private double m_voltage = 0.0;
  private double m_desiredAngle;

  public TurretIOSim() {
    var turretPlant =
        LinearSystemId.createDCMotorSystem(
            TurretConstants.kSimGearbox, TurretConstants.kSimMOI, TurretConstants.kSimGearing);

    m_sim = new DCMotorSim(turretPlant, TurretConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(TurretInputs inputs) {
    m_sim.setInputVoltage(m_voltage);
    m_sim.update(0.02);

    inputs.currentAngle = m_sim.getAngularPosition().in(Degrees);
    inputs.desiredAngle = m_desiredAngle;
    inputs.velocityRPS = m_sim.getAngularVelocityRPM() / 60;
    inputs.accelerationRPSSq =
        edu.wpi.first.math.util.Units.radiansToRotations(m_sim.getAngularAccelerationRadPerSecSq());
    inputs.current = m_sim.getCurrentDrawAmps();
    inputs.voltage = m_voltage;

    inputs.statorCurrent = 0.0;
    inputs.temperature = 0.0;
  }

  @Override
  public void setAngle(Rotation2d desiredAngle, double feedforward) {
    m_controller.setSetpoint(desiredAngle.getDegrees());
  }

  @Override
  public void setPID(double P, double I, double D) {
    m_controller.setPID(P, I, D);
  }

  @Override
  public void setVoltage(double voltage) {
    m_voltage = voltage;
  }

  @Override
  public void resetEncoder() {
    // Not for SIM
  }
}
