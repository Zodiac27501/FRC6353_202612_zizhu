package frc.robot.subsystems;


import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
    TalonFX pivot = new TalonFX(60);
    TalonFX intake = new TalonFX(50);

    public Intake() {
        pivot.getConfigurator().apply(new TalonFXConfiguration());
        intake.getConfigurator().apply(new TalonFXConfiguration());

        pivot.getConfigurator().apply(new Slot0Configs().withKP(6).withKG(0.3).withGravityType(GravityTypeValue.Arm_Cosine).withGravityArmPositionOffset(-0.15));
        pivot.getConfigurator().apply(new FeedbackConfigs().withSensorToMechanismRatio(1225.0 / 48.0));
        pivot.getConfigurator().apply(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast));
        pivot.getConfigurator().apply(new VoltageConfigs().withPeakReverseVoltage(-6).withPeakForwardVoltage(2));
        intake.getConfigurator().apply(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake));

        pivot.setPosition(0.8);

        setDefaultCommand(idle());
    }

    public Command idle() {
        return runOnce(() -> {
                    intake.stopMotor();
                    pivot.stopMotor();
                }
        );
    }

    public Command intake() {
        return run(() -> {
            pivot.setControl(new PositionVoltage(0.1));
            intake.setControl(new VoltageOut(8));
        });
    }

    public Command outtake() {
        return run(() -> {
            pivot.setControl(new PositionVoltage(0));
            intake.setControl(new VoltageOut(-8));
        });
    }

    public Command shoot() {
        return run(() -> {
            intake.stopMotor();
            pivot.setControl(new PositionVoltage(0.8));
        });
    }

    // 禁用时：停止所有电机
    public Command stop() {
        return run(() -> {
            intake.stopMotor();
            pivot.stopMotor();
        });
    }
}
