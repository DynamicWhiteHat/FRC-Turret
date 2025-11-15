package frc.robot.subsystems.Turret.Turret;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {
  @AutoLog
  public static class TurretInputs {
    public double desiredAngle;
    public double currentAngle;
    public double velocityRPS;
    public double accelerationRPSSq;
    public double current;
    public double statorCurrent;
    public double voltage;
    public double temperature;
  }

  public void updateInputs(TurretInputs inputs);

  public void setVoltage(double voltage);

  public void setAngle(Rotation2d desiredAngle, double feedforward);

  public void setPID(double P, double I, double D);

  public void resetEncoder();
}
