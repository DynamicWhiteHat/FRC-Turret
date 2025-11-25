package frc.robot.subsystems.Turret.Flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {
  @AutoLog
  public static class FlywheelInputs {
    public double topVelocityRPS;
    public double topAccelerationRPSSq;
    public double topCurrent;
    public double topStatorCurrent;
    public double topVoltage;
    public double topTemperature;
    public double bottomVelocityRPS;
    public double bottomAccelerationRPSSq;
    public double bottomCurrent;
    public double bottomStatorCurrent;
    public double bottomVoltage;
    public double bottomTemperature;
  }

  public void updateInputs(FlywheelInputs inputs);

  public void runFlywheel(double speed);

  public void setVoltage(double voltage);

  public void stopFlywheel();

  public void setPIDFF(double P, double I, double D, double S);
}
