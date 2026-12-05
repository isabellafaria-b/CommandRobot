package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Calculo;
import frc.robot.Constants.armConstants;
import frc.robot.subsystems.ArmSubsystem;

public class Braco extends Command {
  // Variáveis
  public static double trigelaE, trigelaD;
  public static boolean botaoAnalDir, botaoAnalEsq;
  private final double deadzone = armConstants.pidDeadzone;
  double comando = 0.0;

  // Objetos
  private final Joystick fred;
  private final ArmSubsystem braco;

  public Braco(ArmSubsystem subsystem, Joystick fred) {
    this.fred = fred;
    this.braco = subsystem;

    addRequirements(subsystem);
  }

  public void Objetos() {
    // triggers
      trigelaD = fred.getRawAxis(3);
      trigelaE = fred.getRawAxis(2);
  }

  public void triggers() {
    double sobe = MathUtil.applyDeadband(trigelaD, armConstants.pidDeadzone);
    double desce = MathUtil.applyDeadband(trigelaE, armConstants.pidDeadzone);

    if (Braco.trigelaE > deadzone) {
      Calculo.velBraco = -trigelaE;
      comando = -desce;
    } else if (Braco.trigelaD > deadzone) {
      Calculo.velBraco = trigelaD;
      comando = sobe;
    }
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    Objetos();
    triggers();

    double comando = 0.0;
    if(fred.getRawButtonPressed(9)){
      braco.setPosicao(armConstants.rotacao);
    } else if(fred.getRawButtonPressed(10)){
      braco.setPosicao(armConstants.rotacaoVolta);
    }

    braco.setManual(comando);
  }

  @Override
  public void end(boolean interrupted) {
    braco.DriveBraco(0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
