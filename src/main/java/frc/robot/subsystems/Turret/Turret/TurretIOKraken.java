package frc.robot.subsystems.Turret.Turret;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ConnectedMotorValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.util.CtreBaseRefreshManager;
import java.util.List;

public class TurretIOKraken implements TurretIO {
  private TalonFX m_motor;

  private StatusSignal<ConnectedMotorValue> m_connectedMotor;
  private StatusSignal<AngularVelocity> m_motorVelocity;
  private StatusSignal<AngularAcceleration> m_motorAcceleration;
  private StatusSignal<Current> m_motorCurrent;
  private StatusSignal<Current> m_motorStatorCurrent;
  private StatusSignal<Voltage> m_motorVoltage;
  private StatusSignal<Temperature> m_motorTemperature;
  private Rotation2d m_currentAngle;
  private Rotation2d m_desiredAngle;

  private final TalonFXConfiguration m_config;
  private final VoltageOut m_voltageOut = new VoltageOut(0.0).withEnableFOC(true);
  private PositionVoltage m_positionControl = new PositionVoltage(0.0).withSlot(0);

  public TurretIOKraken(int motorPort) {
    m_motor = new TalonFX(motorPort);

    var currentLimits =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(CurrentLimitConstants.kTurretDefaultSupplyLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(CurrentLimitConstants.kTurretDefaultStatorLimit);

    var feedbackConfig =
        new FeedbackConfigs().withSensorToMechanismRatio(TurretConstants.kTurretGearRatio);

    var motorOutput = new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake);

    m_config =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withFeedback(feedbackConfig)
            .withMotorOutput(motorOutput);

    m_motor.getConfigurator().apply(m_config);

    m_connectedMotor = m_motor.getConnectedMotor();
    m_motorVelocity = m_motor.getVelocity();
    m_motorAcceleration = m_motor.getAcceleration();
    m_motorVoltage = m_motor.getMotorVoltage();
    m_motorCurrent = m_motor.getSupplyCurrent();
    m_motorStatorCurrent = m_motor.getStatorCurrent();
    m_motorTemperature = m_motor.getDeviceTemp();
    m_currentAngle = Rotation2d.fromDegrees(m_motor.getPosition().getValueAsDouble());

    // acceleration is important for some of our logic so higher frequency
    BaseStatusSignal.setUpdateFrequencyForAll(100.0, m_motorAcceleration);

    // all of these are for logging so we can use a lower frequency
    BaseStatusSignal.setUpdateFrequencyForAll(
        75.0,
        m_connectedMotor,
        m_motorVelocity,
        m_motorVoltage,
        m_motorCurrent,
        m_motorStatorCurrent,
        m_motorTemperature);

    ParentDevice.optimizeBusUtilizationForAll(m_motor);

    if (Constants.kUseBaseRefreshManager) {
      CtreBaseRefreshManager.addSignals(
          List.of(
              m_connectedMotor,
              m_motorVelocity,
              m_motorAcceleration,
              m_motorVoltage,
              m_motorCurrent,
              m_motorStatorCurrent,
              m_motorTemperature));
    }
  }

  @Override
  public void updateInputs(TurretInputs inputs) {
    if (!Constants.kUseBaseRefreshManager) {
      BaseStatusSignal.refreshAll(
          m_motorVelocity,
          m_motorAcceleration,
          m_motorVoltage,
          m_motorCurrent,
          m_motorStatorCurrent,
          m_motorTemperature);
    }

    inputs.desiredAngle = m_desiredAngle.getDegrees();
    inputs.currentAngle = m_currentAngle.getDegrees();
    inputs.velocityRPS = m_motorVelocity.getValue().in(RotationsPerSecond);
    inputs.accelerationRPSSq = m_motorAcceleration.getValue().in(RotationsPerSecondPerSecond);
    inputs.current = m_motorCurrent.getValue().in(Amps);
    inputs.statorCurrent = m_motorStatorCurrent.getValue().in(Amps);
    inputs.voltage = m_motorVoltage.getValue().in(Volts);
    inputs.temperature = m_motorTemperature.getValue().in(Celsius);
  }

  @Override
  public void setVoltage(double voltage) {
    m_motor.setControl(m_voltageOut.withOutput(voltage));
  }

  @Override
  public void setAngle(Rotation2d desiredAngle, double feedforward) {
    double value = desiredAngle.getRadians();
    // clamp vs >360
    value =
        MathUtil.clamp(
            value, TurretConstants.kMinAngle.getRadians(), TurretConstants.kMaxAngle.getRadians());
    desiredAngle = Rotation2d.fromRadians(value);

    m_desiredAngle = desiredAngle;
    m_motor.setControl(
        m_positionControl.withPosition(desiredAngle.getRotations()).withFeedForward(feedforward));
  }

  @Override
  public void setPID(double P, double I, double D) {
    var slot0Configs = new Slot0Configs();
    slot0Configs.kP = P;
    slot0Configs.kI = I;
    slot0Configs.kD = D;
    m_motor.getConfigurator().apply(slot0Configs);
  }

  @Override
  public void resetEncoder() {
    m_motor.setPosition(0);
  }
  // wrist
}
