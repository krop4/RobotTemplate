// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CollectorSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IndexerSubsystem;

/**
 * כאן "מרכיבים" את הרובוט: יוצרים את כל המערכות ומחברים אותן לכפתורים בשלט.
 */
public class RobotContainer {
    // מהירות מקסימלית של הרובוט (מטר/שנייה) ומהירות סיבוב מקסימלית (רדיאנים/שנייה)
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    // "בקשות" לסוורב - כל אחת היא דרך אחרת לנהוג:
    // FieldCentric = נהיגה יחסית למגרש ("קדימה" בשלט = קדימה במגרש, לא משנה לאן הרובוט פונה)
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake(); // גלגלים ב-X, הרובוט נעמד במקום
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();       // מכוון את כל הגלגלים לזווית אחת

    private final Telemetry logger = new Telemetry(MaxSpeed); // שולח נתוני נסיעה לדשבורד ולוגים

    private final CommandPS5Controller joystick = new CommandPS5Controller(0); // שלט PS5 בפורט 0

    // הסוורב עצמו - נבנה מההגדרות ב-TunerConstants
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // מערכת האיסוף (זרוע + רולרים)
    public final CollectorSubsystem collector = new CollectorSubsystem();

    // האינדקסר - מערכת נפרדת, אבל עוקב אחרי הרולרים של האיסוף
    public final IndexerSubsystem indexer = new IndexerSubsystem();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        // פקודת ברירת המחדל: ג'ויסטיק שמאלי = נסיעה לכל כיוון, ג'ויסטיק ימני = סיבוב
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
        // כשהרובוט ב-Disable - המנועים לא מקבלים כוח
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // האינדקסר רץ תמיד בכיוון של הרולרים, ועוצר כשהם עוצרים
        indexer.setDefaultCommand(indexer.follow(collector::getRollerVolts));

        // L2: איסוף - פותח ומושך כדורים פנימה. לחיצה נוספת סוגרת
        joystick.L2().onTrue(collector.toggle());
        // R2: פליטה - אותו דבר, רק שהרולרים והאינדקסר מסתובבים הפוך
        joystick.R2().onTrue(collector.toggleEject());

        // לחיצה על ה-Touchpad: "מאפס" את הכיוון - לאן שהרובוט פונה עכשיו זה "קדימה"
        joystick.touchpad().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize); // מחבר את ה-Telemetry לסוורב
    }

    // האוטונומי: מאפס כיוון, נוסע קדימה לאט (0.5 מ'/ש') 5 שניות, ועוצר
    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}
