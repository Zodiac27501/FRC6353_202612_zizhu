package frc.robot.subsystems;


import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Shooter extends SubsystemBase {
    TalonFX leftShooter = new TalonFX(5);
    TalonFX mainShooter = new TalonFX(7);
    TalonFX rightShooter = new TalonFX(3);
    TalonFX feeder1 = new TalonFX(44);
    TalonFX feeder2 = new TalonFX(1);

    AngularVelocity shooterSpeed = Units.RotationsPerSecond.of(50); // TODO
    AngularVelocity tolerance = Units.RotationsPerSecond.of(0.5);

    // 喂球电机：全速电压与待机低速反转比例
    private static final double kFullVoltage = 12.0;
    private static final double kIdleReverseRatio = 0.15; // 待机反转 = 全速的 15%（0.1~0.2 可调）

    // 飞轮开关：三角形=启动、圆形=停止；与 R2 无关
    private boolean flywheelEnabled = false;

    public Shooter() {
        leftShooter.getConfigurator().apply(new TalonFXConfiguration());
        mainShooter.getConfigurator().apply(new TalonFXConfiguration());
        rightShooter.getConfigurator().apply(new TalonFXConfiguration());
        feeder1.getConfigurator().apply(new TalonFXConfiguration());
        feeder2.getConfigurator().apply(new TalonFXConfiguration());

        leftShooter.setControl(new Follower(7, MotorAlignmentValue.Aligned));
        rightShooter.setControl(new Follower(7, MotorAlignmentValue.Aligned));

        mainShooter.getConfigurator().apply(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast));
        mainShooter.getConfigurator().apply(new Slot0Configs().withKP(0.2).withKD(0.005).withKS(0.18).withKV(0.11));
        feeder1.getConfigurator().apply(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive).withNeutralMode(NeutralModeValue.Brake));
        feeder2.getConfigurator().apply(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake));

        setDefaultCommand(idle());
    }

    public Command idle() {
        // 待机：feeder1 恒低速反转；feeder2 在飞轮启动(△)后全速正转，否则低速反转
        return run(() -> {
            feeder1.setControl(new VoltageOut(-kFullVoltage * kIdleReverseRatio));
            if (flywheelEnabled) {
                feeder2.setControl(new VoltageOut(kFullVoltage));
            } else {
                feeder2.setControl(new VoltageOut(-kFullVoltage * kIdleReverseRatio));
            }
        });
    }

    // 三角形：启动飞轮，持续保持 50 RPS，直到按圆形停止
    public Command startFlywheel() {
        return runOnce(() -> flywheelEnabled = true);
    }

    // 圆形：停止飞轮
    public Command stopFlywheel() {
        return runOnce(() -> {
            flywheelEnabled = false;
            mainShooter.stopMotor();
        });
    }

    // R2：全力正转喂球（不控制飞轮）
    public Command feed() {
        return run(() -> {
            feeder1.setControl(new VoltageOut(kFullVoltage));
            feeder2.setControl(new VoltageOut(kFullVoltage));
        });
    }

    // 吐球：feeders 全力反转
    public Command reverse() {
        return run(() -> {
            feeder1.setControl(new VoltageOut(-kFullVoltage));
            feeder2.setControl(new VoltageOut(-kFullVoltage));
        });
    }

    // 禁用时：停止所有电机（含飞轮，双保险）
    public Command stop() {
        return run(() -> {
            feeder1.stopMotor();
            feeder2.stopMotor();
            mainShooter.stopMotor();
        });
    }

    // 飞轮转速由开关状态持续驱动（与当前正在执行的命令无关）
    @Override
    public void periodic() {
        // 机器人禁用时自动关飞轮（防止 e-stop 后飞轮仍被驱动）
        if (DriverStation.isDisabled()) {
            flywheelEnabled = false;
        }
        if (flywheelEnabled) {
            mainShooter.setControl(new VelocityVoltage(shooterSpeed));
        }
    }
}

