package frc.robot.subsystems;


import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hopper extends SubsystemBase {
    TalonFX hopper = new TalonFX(2);

    // 全速电压（V）与低速比例
    private static final double kFullVoltage = 12.0;
    private static final double kSlowRatio = 0.15; // 低速 = 全速的 15%（0.1~0.2 可调）

    public Hopper() {
        hopper.getConfigurator().apply(new TalonFXConfiguration());

        hopper.getConfigurator().apply(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive).withNeutralMode(NeutralModeValue.Brake));

        setDefaultCommand(idle());
    }

    // 其他时候：不转
    public Command idle() {
        return run(() -> hopper.stopMotor());
    }

    // L2 取球：低速正转（把球往 shooter 方向推）
    public Command slowForward() {
        return run(() -> hopper.setControl(new VoltageOut(kFullVoltage * kSlowRatio)));
    }

    // R2 发射：全力正转
    public Command forward() {
        return run(() -> hopper.setControl(new VoltageOut(kFullVoltage)));
    }

    // 吐球：全力反转
    public Command reverse() {
        return run(() -> hopper.setControl(new VoltageOut(-kFullVoltage)));
    }

    // 禁用时：停止电机
    public Command stop() {
        return run(() -> hopper.stopMotor());
    }
}
