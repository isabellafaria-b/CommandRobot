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
  private double comandoManual = 0.0;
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
    pid.setIntegratorRange(-0.1, 0.1);
  }

  public double getPosicaoAtual(){
    return armEncoder.getPosition();
  }

  public void setManual(double comando){
    comandoManual = MathUtil.clamp(comando, -1.0, 1.0);
  }

  public void setPosicao(double rotacao){
    rotacaoAlvo = rotacao;
    pid.reset();
    segurando = true;
  }

  public void calculo(double velB) {
    if(Math.abs(velB) > 0.001){
      segurando = false;
      armMotor.set(velB);
      return;
    } else if(segurando){
      segurando = false;
      pid.reset();
    }
  }

  private double saidaManual(double comando, double posicao){
    // fazer o comando manual
    double saida = comando;
    return saida;
  }

  @Override
  public void periodic() {
    double posicao = getPosicaoAtual();
    double saida = 1; // tiar o 1 depois

    if(comandoManual != 0.0){
      segurando = false;
    } else{
      if(!segurando){
      rotacaoAlvo = MathUtil.clamp(posicao, 0.0, 30.0);
      pid.reset();
      segurando = true;
    }
    saida = MathUtil.clamp(pid.calculate(posicao, rotacaoAlvo), -0.4, 0.4);
    }

    armMotor.set(saida);
    Calculo.velBraco = saida;

    SmartDashboard.putNumber("Posicao do braco", posicao);
    SmartDashboard.putNumber("Saida", saida);
  }

  public void DriveBraco(double velB){
    Calculo.velBraco = velB;

   armMotor.set(velB);
  }
}
