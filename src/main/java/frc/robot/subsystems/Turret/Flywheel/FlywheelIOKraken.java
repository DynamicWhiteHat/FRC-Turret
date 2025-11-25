package frc.robot.subsystems.Turret.Flywheel;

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
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.FlywheelConstants;
import frc.robot.util.CtreBaseRefreshManager;
import java.util.List;

public class FlywheelIOKraken implements FlywheelIO {
  private TalonFX m_topMotor;
  private TalonFX m_bottomMotor;

  private StatusSignal<AngularVelocity> m_topMotorVelocity;
  private StatusSignal<AngularAcceleration> m_topMotorAcceleration;
  private StatusSignal<Current> m_topMotorCurrent;
  private StatusSignal<Current> m_topMotorStatorCurrent;
  private StatusSignal<Voltage> m_topMotorVoltage;
  private StatusSignal<Temperature> m_topMotorTemperature;

  private StatusSignal<AngularVelocity> m_bottomMotorVelocity;
  private StatusSignal<AngularAcceleration> m_bottomMotorAcceleration;
  private StatusSignal<Current> m_bottomMotorCurrent;
  private StatusSignal<Current> m_bottomMotorStatorCurrent;
  private StatusSignal<Voltage> m_bottomMotorVoltage;
  private StatusSignal<Temperature> m_bottomMotorTemperature;

  private final TalonFXConfiguration m_config;
  private final VoltageOut m_voltageOut = new VoltageOut(0.0).withEnableFOC(true);

  public FlywheelIOKraken(int topMotorPort, int bottomMotorPort) {
    m_topMotor = new TalonFX(topMotorPort);
    m_bottomMotor = new TalonFX(bottomMotorPort);
    var currentLimits =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(CurrentLimitConstants.kFlywheelDefaultSupplyLimit)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(CurrentLimitConstants.kFlywheelDefaultStatorLimit);

    var feedbackConfig =
        new FeedbackConfigs().withSensorToMechanismRatio(FlywheelConstants.kFlywheelGearRatio);

    var motorOutput = new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake);

    m_config =
        new TalonFXConfiguration()
            .withCurrentLimits(currentLimits)
            .withFeedback(feedbackConfig)
            .withMotorOutput(motorOutput);

    m_topMotor.getConfigurator().apply(m_config);
    m_bottomMotor.getConfigurator().apply(m_config);

    m_topMotorVelocity = m_topMotor.getVelocity();
    m_topMotorAcceleration = m_topMotor.getAcceleration();
    m_topMotorVoltage = m_topMotor.getMotorVoltage();
    m_topMotorCurrent = m_topMotor.getSupplyCurrent();
    m_topMotorStatorCurrent = m_topMotor.getStatorCurrent();
    m_topMotorTemperature = m_topMotor.getDeviceTemp();

    m_bottomMotorVelocity = m_bottomMotor.getVelocity();
    m_bottomMotorAcceleration = m_bottomMotor.getAcceleration();
    m_bottomMotorVoltage = m_bottomMotor.getMotorVoltage();
    m_bottomMotorCurrent = m_bottomMotor.getSupplyCurrent();
    m_bottomMotorStatorCurrent = m_bottomMotor.getStatorCurrent();
    m_bottomMotorTemperature = m_bottomMotor.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(100.0, m_topMotorAcceleration);
    BaseStatusSignal.setUpdateFrequencyForAll(100.0, m_bottomMotorAcceleration);

    BaseStatusSignal.setUpdateFrequencyForAll(
        75.0,
        m_topMotorVelocity,
        m_topMotorVoltage,
        m_topMotorCurrent,
        m_topMotorStatorCurrent,
        m_topMotorTemperature,
        m_bottomMotorVelocity,
        m_bottomMotorVoltage,
        m_bottomMotorCurrent,
        m_bottomMotorStatorCurrent,
        m_bottomMotorTemperature);

    ParentDevice.optimizeBusUtilizationForAll(m_topMotor, m_bottomMotor);

    if (Constants.kUseBaseRefreshManager) {
      CtreBaseRefreshManager.addSignals(
          List.of(
              m_topMotorVelocity,
              m_topMotorVoltage,
              m_topMotorCurrent,
              m_topMotorStatorCurrent,
              m_topMotorTemperature,
              m_bottomMotorVelocity,
              m_bottomMotorVoltage,
              m_bottomMotorCurrent,
              m_bottomMotorStatorCurrent,
              m_bottomMotorTemperature));
    }
  }

  @Override
  public void updateInputs(FlywheelInputs inputs) {
    if (!Constants.kUseBaseRefreshManager) {
      BaseStatusSignal.refreshAll(
          m_topMotorVelocity,
          m_topMotorVoltage,
          m_topMotorCurrent,
          m_topMotorStatorCurrent,
          m_topMotorTemperature,
          m_bottomMotorVelocity,
          m_bottomMotorVoltage,
          m_bottomMotorCurrent,
          m_bottomMotorStatorCurrent,
          m_bottomMotorTemperature);
    }
    inputs.topVelocityRPS = m_topMotorVelocity.getValue().in(RotationsPerSecond);
    inputs.topAccelerationRPSSq = m_topMotorAcceleration.getValue().in(RotationsPerSecondPerSecond);
    inputs.topCurrent = m_topMotorCurrent.getValue().in(Amps);
    inputs.topStatorCurrent = m_topMotorStatorCurrent.getValue().in(Amps);
    inputs.topVoltage = m_topMotorVoltage.getValue().in(Volts);
    inputs.topTemperature = m_topMotorTemperature.getValue().in(Celsius);

    inputs.bottomVelocityRPS = m_bottomMotorVelocity.getValue().in(RotationsPerSecond);
    inputs.bottomAccelerationRPSSq =
        m_bottomMotorAcceleration.getValue().in(RotationsPerSecondPerSecond);
    inputs.bottomCurrent = m_bottomMotorCurrent.getValue().in(Amps);
    inputs.bottomStatorCurrent = m_bottomMotorStatorCurrent.getValue().in(Amps);
    inputs.bottomVoltage = m_bottomMotorVoltage.getValue().in(Volts);
    inputs.bottomTemperature = m_bottomMotorTemperature.getValue().in(Celsius);
  }

  @Override
  public void setVoltage(double voltage) {
    m_topMotor.setControl(m_voltageOut.withOutput(voltage));
    m_bottomMotor.setControl(m_voltageOut.withOutput(voltage));
  }

  @Override
  public void runFlywheel(double speed) {
    m_topMotor.set(speed);
    m_bottomMotor.set(speed);
  }

  @Override
  public void stopFlywheel() {
    m_topMotor.set(0);
    m_bottomMotor.set(0);
  }

  @Override
  public void setPIDFF(double P, double I, double D, double S) {
    var slot0Configs = new Slot0Configs();
    slot0Configs.kP = P;
    slot0Configs.kI = I;
    slot0Configs.kD = D;
    slot0Configs.kS = S;
    m_topMotor.getConfigurator().apply(slot0Configs);
    m_bottomMotor.getConfigurator().apply(slot0Configs);
  }
}
