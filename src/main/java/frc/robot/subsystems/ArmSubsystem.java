package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Calculo;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.armConstants;

public class ArmSubsystem extends SubsystemBase {
  // Objetos
  private final SparkMax armMotor = new SparkMax(MotorConstants.braco,
     MotorType.kBrushless);
  private final RelativeEncoder armEncoder = armMotor.getEncoder();

  // PID
  private final PIDController pid = new PIDController(
    armConstants.kP, armConstants.kI, armConstants.kD);

  // Variáveis
  private double rotacaoAlvo = 0.0;
  private boolean segurando = false;

  public ArmSubsystem() {
    SparkMaxConfig configBraco = new SparkMaxConfig();
      configBraco.idleMode(IdleMode.kBrake);
      configBraco.smartCurrentLimit(20);
      armMotor.configure(configBraco, ResetMode.kResetSafeParameters,
         PersistMode.kPersistParameters);

    armEncoder.setPosition(0);
    pid.setTolerance(armConstants.tolerancia);
  }

  public double getPosicaoAtual(){
    return armEncoder.getPosition();
  }

  public void setVelArm(double velB){
    if(Math.abs(velB) > 0.001){
      segurando = true;
      armMotor.set(velB);
    } else if(segurando){
      segurando = false;
      pid.reset();
    }
  }

  public void setPosicao(double rotacao){
    rotacaoAlvo = MathUtil.clamp(rotacao, armConstants.limiteMin, armConstants.limiteMax);
    armMotor.set(rotacao);
  }

  @Override
  public void periodic() {
    double posicao = getPosicaoAtual();
    double comando = MathUtil.clamp(Calculo.velBraco, -1, 1);

    if(comando != 0.0){
      double taxa = comando > 0
        ? 12.0
        : 6.0;
      rotacaoAlvo += comando * taxa * armConstants.periodo;

      rotacaoAlvo = MathUtil.clamp(rotacaoAlvo, posicao - 0.6, posicao + 0.6);
    }

    double saida = pid.calculate(posicao, rotacaoAlvo);
    saida = MathUtil.clamp(saida, -0.4, 0.8);
    armMotor.set(saida);

    SmartDashboard.putNumber("Posicao do braco", posicao);
    SmartDashboard.putNumber("Velocidade do braço", saida);
    SmartDashboard.putNumber("Comando do braço", comando);
    SmartDashboard.putBoolean("Braço no alvo", pid.atSetpoint());
  }
}
