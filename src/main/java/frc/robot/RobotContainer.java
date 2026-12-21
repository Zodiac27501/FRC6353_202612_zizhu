package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

public class RobotContainer {
    private final double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(Units.MetersPerSecond) * 0.60; // 限速 60%（约 3.07 m/s）
    private final double MaxAngularRate = Units.RotationsPerSecond.of(0.75).in(Units.RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.05).withRotationalDeadband(MaxAngularRate * 0.05) // Add a 5% deadband
            .withDriveRequestType(DriveRequestType.Velocity); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandPS5Controller joystick = new CommandPS5Controller(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public final Intake intake = new Intake();
    public final Hopper hopper = new Hopper();
    public final Shooter shooter = new Shooter();

    public RobotContainer() {
        configureBindings();
        drivetrain.seedFieldCentric();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        RobotModeTriggers.disabled().whileTrue(drivetrain.applyRequest(SwerveRequest.Idle::new).ignoringDisable(true));
        RobotModeTriggers.disabled().whileTrue(intake.stop().ignoringDisable(true));
        RobotModeTriggers.disabled().whileTrue(hopper.stop().ignoringDisable(true));
        RobotModeTriggers.disabled().whileTrue(shooter.stop().ignoringDisable(true));

        joystick.cross().whileTrue(drivetrain.applyRequest(() -> brake));

        // Reset the field-centric heading on left bumper press.
        joystick.options().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        joystick.L2().whileTrue(intake.intake()).whileTrue(hopper.slowForward());  // 取球：intake + hopper 低速正转（feeder 保持默认低速反转）
        joystick.L1().whileTrue(intake.outtake()).whileTrue(hopper.reverse()).whileTrue(shooter.reverse());  // 吐球：intake + hopper/feeders 全力反转
        joystick.R2().whileTrue(intake.shoot()).whileTrue(hopper.forward()).whileTrue(shooter.feed());  // 发射：intake 抬起 + hopper/feeders 全力正转
        joystick.triangle().onTrue(shooter.startFlywheel());  // 三角形：启动飞轮
        joystick.circle().onTrue(shooter.stopFlywheel());     // 圆形：停止飞轮

        drivetrain.registerTelemetry(logger::telemeterize);
    }
}
