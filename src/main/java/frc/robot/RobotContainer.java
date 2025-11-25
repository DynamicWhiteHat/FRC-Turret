package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.RobotState.RobotAction;
import frc.robot.subsystems.Turret.Flywheel.FlywheelIOKraken;
import frc.robot.subsystems.Turret.Flywheel.FlywheelIOSim;
import frc.robot.subsystems.Turret.Shooter;
import frc.robot.subsystems.Turret.Turret.TurretIOKraken;
import frc.robot.subsystems.Turret.Turret.TurretIOSim;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

public class RobotContainer {
  private final CommandXboxController m_controller =
      new CommandXboxController(Constants.Ports.kDriverControllerPort);
  private Shooter m_shooter;

  public RobotContainer() {
    configureSubsystems();
    configureCommands();
    configureBindings();
    configureControllers();
  }

  private void configureSubsystems() {
    switch (Constants.kCurrentMode) {
      case REAL:
        m_shooter = new Shooter(new TurretIOKraken(1), new FlywheelIOKraken(1, 2));
        break;
      case PROTO:
      case SIM:
        for (int i = 0; i < 100; i++) {
          System.out.println("Sim");
        }
        m_shooter = new Shooter(new TurretIOSim(), new FlywheelIOSim());
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case REPLAY:
    }
  }

  private void configureCommands() {
    RobotState.startInstance(m_shooter);
  }

  private void configureControllers() {
    m_controller
        .rightTrigger()
        .onTrue(
            Commands.runOnce(
                () -> {
                  Logger.recordOutput("here", true);
                  RobotState.getInstance().updateRobotAction(RobotAction.kShooting);
                }));
    m_controller
        .rightTrigger()
        .onFalse(
            Commands.runOnce(
                () -> {
                  Logger.recordOutput("here", false);
                  RobotState.getInstance().updateRobotAction(RobotAction.kTeleopDefault);
                }));
  }

  private void configureBindings() {}

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
