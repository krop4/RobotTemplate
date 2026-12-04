// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CollectorSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IndexerSubsystem;
import frc.robot.subsystems.KickerSubsystem;
import frc.robot.subsystems.ShooterSubsystem;

/**
 * כאן "מרכיבים" את הרובוט: יוצרים את כל המערכות ומחברים אותן לכפתורים בשלט.
 */
public class RobotContainer {
    // מהירות מקסימלית של הרובוט (מטר/שנייה) ומהירות סיבוב מקסימלית (רדיאנים/שנייה)
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    //המהירות של הקיקר
    private double kickerSpeed = 1.0;
    //המהירות של הירי
    private static final double SHOOT_RPS = 40;

    /* Setting up bindings for necessary control of the swerve drive platform */
    // "בקשות" לסוורב - כל אחת היא דרך אחרת לנהוג:
    // FieldCentric = נהיגה יחסית למגרש ("קדימה" בשלט = קדימה במגרש, לא משנה לאן הרובוט פונה)
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake(); // גלגלים ב-X, הרובוט נעמד במקום
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();       // מכוון את כל הגלגלים לזווית אחת

    private final Telemetry logger = new Telemetry(MaxSpeed); // שולח נתוני נסיעה לדשבורד ולוגים

    private final CommandPS5Controller joystick1 = new CommandPS5Controller(0);
    private final CommandPS5Controller joystick2 = new CommandPS5Controller(1); // שלט PS5 בפורט 0

    // הסוורב עצמו - נבנה מההגדרות ב-TunerConstants
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // מערכת האיסוף (זרוע + רולרים)
    public final CollectorSubsystem collector = new CollectorSubsystem();

    //הקיקר של הירי
    public final KickerSubsystem kicker = new KickerSubsystem();

    //ירי
    public final ShooterSubsystem shooter = new ShooterSubsystem();

    // האינדקסר - מערכת נפרדת, אבל עוקב אחרי הרולרים של האיסוף
    public final IndexerSubsystem indexer = new IndexerSubsystem();

    /** בורר האוטונומי. מופיע בדשבורד ומתמלא לבד בכל ה-Autos מאפליקציית PathPlanner. */
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        configureBindings();

        // פקודות לאוטונומי של PathPlanner. השם כאן חייב להיות זהה בדיוק לשם באפליקציה.
        // חייב להיות לפני buildAutoChooser, אחרת ה-Autos נטענים בלי הפקודות.
        // collect: פותח את האיסוף ומדליק רולרים. נגמר כשהזרוע פתוחה, הרולרים ממשיכים לעבוד
        NamedCommands.registerCommand("collect", collector.openAndStart());
        // shoot: יורה 3 שניות במהירות של הירי מהאיסוף (40), ואז ממשיכים לחלק הבא
        NamedCommands.registerCommand("shoot", shootAt(() -> 40).withTimeout(3.0));

        SendableChooser<Command> chooser;
        try {
            // סורק את src/main/deploy/pathplanner ומוסיף כל Auto לרשימה
            chooser = AutoBuilder.buildAutoChooser();
        } catch (Exception ex) {
            // עוד אין הגדרות PathPlanner (לא פתחו את האפליקציה) - ממשיכים בלי
            DriverStation.reportWarning("PathPlanner autos not available: " + ex.getMessage(), false);
            chooser = new SendableChooser<>();
        }
        // תמיד זמין כגיבוי, גם בלי PathPlanner
        chooser.addOption("Drive forward 5s", driveForwardAuto());
        autoChooser = chooser;
        SmartDashboard.putData("Auto Mode", autoChooser);
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        // פקודת ברירת המחדל: ג'ויסטיק שמאלי = נסיעה לכל כיוון, ג'ויסטיק ימני = סיבוב
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick1.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick1.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick1.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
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
        joystick1.L2().onTrue(collector.toggle());
        // R2: פליטה - אותו דבר, רק שהרולרים והאינדקסר מסתובבים הפוך
        joystick1.R2().onTrue(collector.toggleEject());


        //עוצר את הרולרים
        /* 
        joystick1.triangle().onTrue(Commands.runOnce(() -> {
            collector.stopRollers();
        }, collector));
        */

        
        
//יורה מהאיסוף - המהירות כתובה כאן
        joystick2.R2().whileTrue(shootAt(() -> 40));

        //יורה מהטראנץ - המהירות כתובה כאן
        joystick2.L2().whileTrue(shootAt(() -> 41));

        //מסירה לרחוק
        //מוסר חזק - לכיול: המהירות נלקחת מ-Shooter/Target RPS בדשבורד, ואפשר לשנות אותה בלי להעלות קוד
        joystick2.cross().whileTrue(shootAt(shooter::getTargetRps));

        // מפמפם שמפסיקים ללחוץ אז זה פותח
        joystick2.triangle().whileTrue(collector.pump());

        // לחיצה על ה-Touchpad: "מאפס" את הכיוון - לאן שהרובוט פונה עכשיו זה "קדימה"
        joystick1.touchpad().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));


        drivetrain.registerTelemetry(logger::telemeterize); // מחבר את ה-Telemetry לסוורב
    }

    /**
     * ירי במהירות שנותנים: הירי מאיץ -> כשהגיע למהירות הקיקר מתחיל -> רבע שנייה אחריו האינדקסר.
     * כשהאינדקסר מתחיל, גם האיסוף מתחיל לפמפם.
     * אותה מהירות משמשת גם לסיבוב וגם לבדיקה "הגיע למהירות", אז אי אפשר שיהיו שני מספרים שונים.
     */
    private Command shootAt(DoubleSupplier rps) {
        return shooter.runEnd(() -> shooter.setVelocity(rps.getAsDouble()), shooter::stop)
            .alongWith(
                Commands.waitUntil(() -> shooter.atVelocity(rps.getAsDouble())).andThen( // מחכה למהירות
                    kicker.runEnd(() -> kicker.setSpeed(kickerSpeed), kicker::stop)
                        .alongWith(
                            Commands.waitSeconds(0.25).andThen(
                                indexer.runEnd(() -> indexer.setSpeed(1), indexer::stop)
                                    .alongWith(collector.pump()))))); // הפימפום מתחיל יחד עם האינדקסר
    }

    /** מחזיר את האוטונומי שנבחר בדשבורד. */
    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected();
        return selected != null ? selected : Commands.none();
    }

    // אוטונומי גיבוי בלי PathPlanner: מאפס כיוון, נוסע קדימה לאט (0.5 מ'/ש') 5 שניות, ועוצר
    private Command driveForwardAuto() {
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
