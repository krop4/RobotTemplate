// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.ArrayList;
import java.util.List;

/**
 * מערכת האיסוף: זרוע ליניארית שנפתחת החוצה, ובסופה רולרים שמכניסים כדורים.
 */
public class CollectorSubsystem extends SubsystemBase {

  // ---------------- CAN ----------------
  private static final int EXTEND_MOTOR_ID = 55;  // המנוע שפותח/סוגר את הזרוע
  private static final int LEFT_ROLLER_ID = 50;   // רולר שמאלי
  private static final int RIGHT_ROLLER_ID = 51;  // רולר ימני
  private static final CANBus CAN_BUS = new CANBus("subsystems"); // ה-CANivore של כל מה שלא סוורב

  // ---------------- יחס העברה של הזרוע ----------------
  // פלנטרי 5:1 -> גלגלי שיניים 40:40 -> פולי 18:42 -> גלגל שיניים 36 שיניים DP 10 על מסילה
  private static final double GEAR_REDUCTION = 5.0 * (40.0 / 40.0) * (42.0 / 18.0); // = 11.667 סיבובי מנוע לסיבוב גלגל
  private static final double PINION_PITCH_DIAMETER_METERS = (36.0 / 10.0) * 0.0254;  // קוטר: 3.6 אינץ' = 0.09144 מ'
  private static final double METERS_PER_PINION_ROTATION = Math.PI * PINION_PITCH_DIAMETER_METERS; // היקף: 0.2873 מ'
  /** לפי החישוב: 40.61 סיבובי מנוע למטר. אבל במדידה זה לא יצא נכון, ראו למטה. */
  private static final double CALCULATED_ROTATIONS_PER_METER = GEAR_REDUCTION / METERS_PER_PINION_ROTATION;

  // ---------------- גבולות הזרוע (במטרים) ----------------
  public static final double FULL_TRAVEL_METERS = 0.5226040819; // כל התזוזה של המסילה

  // מדידה ברובוט: בפתיחה מלאה Tuner X הראה 0.336426 (עם החישוב הישן), במקום 0.5226.
  // אז מתקנים לפי המדידה: ~26.1 סיבובי מנוע למטר
  private static final double MEASURED_POSITION_AT_FULL_OPEN = 0.336426;
  /** כמה סיבובי מנוע = מטר אחד של תזוזה (לפי המדידה). */
  private static final double MOTOR_ROTATIONS_PER_METER =
      CALCULATED_ROTATIONS_PER_METER * MEASURED_POSITION_AT_FULL_OPEN / FULL_TRAVEL_METERS;
  // נמדד ברובוט: סגור לגמרי = 0.002, פתוח לגמרי = 0.524. עוצרים קצת לפני כל קצה
  public static final double MAX_EXTENSION_METERS = 0.55; // ~9 מ"מ לפני הקצה הפתוח
  public static final double MIN_EXTENSION_METERS = -0.04; // ~13 מ"מ לפני הקצה הסגור

  // ---------------- חיישן סגירה (REV Magnetic Limit Switch) ----------------
  private static final int CLOSED_SWITCH_DIO = 5; // פורט DIO ב-roboRIO 
  /** אצל REV המגע יורד ל-0 כשהמגנט מולו. אם זה הפוך אצלכם - לשנות ל-false. */
  private static final boolean SWITCH_PRESSED_WHEN_LOW = true;
  /** איפה הזרוע נמצאת ברגע שהחיישן נדלק (במטרים). */
  private static final double SWITCH_POSITION_METERS = 0.002;

  /** כמה זמן מקסימום נותנים לזרוע לזוז לפני שמוותרים (שניות). */
  private static final double MOVE_TIMEOUT_SECONDS = 2.0;

  // ---------------- מתח לרולרים ----------------
  private static final double INTAKE_VOLTS = 12.0;  // הכנסת כדורים
  private static final double EJECT_VOLTS = -6.0;  // הוצאת כדורים

  /** מה ביקשנו בלחיצה האחרונה על כפתור ההחלפה. מתחילים סגור. */
  private boolean openRequested = false;

  private final TalonFX extendMotor = new TalonFX(EXTEND_MOTOR_ID, CAN_BUS);
  private final TalonFX leftRoller = new TalonFX(LEFT_ROLLER_ID, CAN_BUS);
  private final TalonFX rightRoller = new TalonFX(RIGHT_ROLLER_ID, CAN_BUS);

  /** המתח האחרון שנתנו לרולרים. משמש כדי לדעת באיזה כיוון הם רצים עכשיו. */
  private double rollerVolts = 0.0;

  private final DigitalInput closedSwitch = new DigitalInput(CLOSED_SWITCH_DIO);
  /** המצב של החיישן בפעם הקודמת, כדי לזהות את הרגע שהוא נדלק. */
  private boolean switchWasPressed = false;

  // "בקשות" שליטה - יוצרים פעם אחת ומשנים רק את הערך (חוסך זיכרון)
  private final MotionMagicVoltage extendRequest = new MotionMagicVoltage(0); // לזוז למיקום בתנועה חלקה
  private final VoltageOut rollerRequest = new VoltageOut(0);                 // לתת מתח קבוע

  public CollectorSubsystem() {
    // ===== הגדרות מנוע הזרוע =====
    TalonFXConfiguration extendConfig = new TalonFXConfiguration();

    // המנוע מחשב לבד את יחס ההעברה, כך שהמיקום יוצא במטרים והמהירות במטר/שנייה
    extendConfig.Feedback.SensorToMechanismRatio = MOTOR_ROTATIONS_PER_METER;

    // גבולות תוכנה: המנוע לא יסכים לזוז מעבר להם, כדי שהזרוע לא תיתקע בקצוות
    extendConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    extendConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_EXTENSION_METERS;
    extendConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    extendConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_EXTENSION_METERS;

    // הגבלת זרם - מגן על המנוע אם משהו נתקע
    extendConfig.CurrentLimits.StatorCurrentLimit = 40;
    extendConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    // Brake = המנוע "מחזיק" את הזרוע במקום כשלא נותנים לו כוח
    extendConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // נבדק ב-Tuner X: מינוס פתח את הזרוע, אז הופכים את הכיוון כדי שפלוס = פתיחה
    extendConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    // קבועי השליטה (יחידות: מטרים). להתחיל עדין ולכוונן
    extendConfig.Slot0.kS = 0.25; // מתח שמתגבר על החיכוך
    extendConfig.Slot0.kV = 3.1;  // מתח לכל 1 מ'/ש' (12V חלקי ~3.8 מ'/ש' מקסימום)
    extendConfig.Slot0.kP = 10;   // מתח לכל מטר של טעות במיקום
    extendConfig.Slot0.kD = 0;

    // בטיחות בזמן בדיקות: אף פעם לא יותר מ-6V (~50% כוח)
    extendConfig.Voltage.PeakForwardVoltage = 6;
    extendConfig.Voltage.PeakReverseVoltage = -6;
    // Motion Magic: מהירות מקסימלית 1 מ'/ש' ותאוצה 3 מ'/ש²
    extendConfig.MotionMagic.MotionMagicCruiseVelocity = 1.0;
    extendConfig.MotionMagic.MotionMagicAcceleration = 6.0;

    extendMotor.getConfigurator().apply(extendConfig); // שולח את ההגדרות למנוע

    // מאפס את המיקום ל-0. חשוב: הזרוע חייבת להיות סגורה לגמרי כשהרובוט נדלק!
    extendMotor.setPosition(0);

    // ===== הגדרות מנועי הרולרים =====
    TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
    rollerConfig.CurrentLimits.StatorCurrentLimit = 40;
    rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    // Coast = הרולרים ממשיכים להסתובב חופשי כשעוצרים
    rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // TODO: לבדוק ב-Tuner X שפלוס בשני הרולרים = הכנסת כדורים. אם אחד הפוך - להחליף לו את הכיוון
    rollerConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    leftRoller.getConfigurator().apply(rollerConfig);
    // הימני מותקן הפוך לשמאלי (מראה), אז הופכים לו את הכיוון
    rollerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    rightRoller.getConfigurator().apply(rollerConfig);
  }

  @Override
  public void periodic() {
    // רץ 50 פעם בשנייה
    boolean pressed = atClosedSwitch();
    // ברגע שהחיישן נדלק - מאפסים את המיקום. ככה הזרוע מתקנת את עצמה
    // גם אם הרובוט נדלק כשהיא לא הייתה סגורה, או אם החגורה החליקה
    if (pressed && !switchWasPressed) {
      extendMotor.setPosition(SWITCH_POSITION_METERS);
    }
    switchWasPressed = pressed;

    SmartDashboard.putBoolean("Collector/closed switch", pressed);
    // הערך הגולמי של הפין. אם הוא לא משתנה בכלל כשמקרבים מגנט - הבעיה בחיווט
    SmartDashboard.putBoolean("Collector/switch raw", closedSwitch.get());
    SmartDashboard.putNumber("Collector/extension (m)", getExtensionMeters());
    // לנהגים: האם האיסוף פתוח לפחות 2/3 מהדרך. לשים ב-Elastic כ-Boolean Box
    SmartDashboard.putBoolean("Collector/Intake Open", isOpen());
    SmartDashboard.putNumber("Collector/left roller volts", leftRoller.getMotorVoltage().getValueAsDouble());
    SmartDashboard.putNumber("Collector/right roller volts", rightRoller.getMotorVoltage().getValueAsDouble());
  }

  // ---------------- פעולות בסיסיות ----------------

  /** מזיז את הזרוע למיקום במטרים (לא יותר מהגבולות). */
  public void setExtension(double meters) {
    double safe = Math.max(MIN_EXTENSION_METERS, Math.min(MAX_EXTENSION_METERS, meters));
    extendMotor.setControl(extendRequest.withPosition(safe));
  }

  /**
   * מפסיק לדחוף לכיוון היעד ומחזיק את הזרוע איפה שהיא נמצאת עכשיו.
   * בלי זה, אם משהו חוסם (למשל כדורים), המנוע ממשיך לדחוף נגד החסימה ושורק.
   */
  public void holdHere() {
    extendMotor.setControl(extendRequest.withPosition(getExtensionMeters()));
  }

  /** האם החיישן המגנטי מזהה שהזרוע סגורה. */
  public boolean atClosedSwitch() {
    return SWITCH_PRESSED_WHEN_LOW != closedSwitch.get();
  }

  /** האיסוף נחשב "פתוח" מ-2/3 מכל התזוזה של המסילה (~0.35 מ'). */
  private static final double OPEN_THRESHOLD_METERS = FULL_TRAVEL_METERS * 2.0 / 3.0;

  /** האם האיסוף פתוח, לפי המיקום האמיתי של הזרוע. */
  public boolean isOpen() {
    return getExtensionMeters() > OPEN_THRESHOLD_METERS;
  }

  /** כמה הזרוע פתוחה עכשיו, במטרים. */
  public double getExtensionMeters() {
    return extendMotor.getPosition().getValueAsDouble();
  }

  /** האם הזרוע הגיעה למיקום (בטווח של 1.5 ס"מ). */
  public boolean atExtension(double meters) {
    return Math.abs(getExtensionMeters() - meters) < 0.015;
  }

  /** נותן את אותו מתח לשני הרולרים. */
  public void setRollerVolts(double volts) {
    rollerVolts = volts;
    leftRoller.setControl(rollerRequest.withOutput(volts));
    rightRoller.setControl(rollerRequest.withOutput(volts));
  }

  /** המתח שהרולרים מקבלים עכשיו. האינדקסר עוקב אחרי זה. */
  public double getRollerVolts() {
    return rollerVolts;
  }

  public void stopRollers() {
    setRollerVolts(0);
  }



  /** כל עוד לוחצים: פותח את הזרוע ומסובב רולרים. כשעוזבים: עוצר וסוגר. */
  public Command collect() {
    return runEnd(() -> {
      setExtension(MAX_EXTENSION_METERS);
      setRollerVolts(INTAKE_VOLTS);
    }, () -> {
      stopRollers();
      setExtension(MIN_EXTENSION_METERS);
    });
  }

  /** כל עוד לוחצים: מסובב את הרולרים הפוך ומוציא כדורים. */
  public Command eject() {
    return runEnd(() -> setRollerVolts(EJECT_VOLTS), this::stopRollers);
  }

  /**
   * פותח את הזרוע עד הסוף. נגמר כשהיא מגיעה, או אחרי הטיימאאוט.
   * הטיימאאוט חשוב: בלעדיו, אם הזרוע נעצרת קצת לפני היעד הפקודה נתקעת,
   * ואז לחיצות הבאות על הכפתור לא עושות כלום עד Disable.
   */
  public Command open() {
    return run(() -> setExtension(MAX_EXTENSION_METERS))
        .until(() -> atExtension(MAX_EXTENSION_METERS))
        .withTimeout(MOVE_TIMEOUT_SECONDS)
        .finallyDo(this::holdHere); // בסוף - מפסיק לדחוף
  }

  /** סוגר את הזרוע עד הסוף (נגמר כשהיא מגיעה, או אחרי הטיימאאוט). */
  public Command close() {
    return run(() -> setExtension(MIN_EXTENSION_METERS))
        .until(() -> atExtension(MIN_EXTENSION_METERS) || atClosedSwitch())
        .withTimeout(MOVE_TIMEOUT_SECONDS)
        .finallyDo(this::holdHere); // בסוף - מפסיק לדחוף
  }

  /** פותח את הזרוע ומפעיל רולרים ואינדקסר במתח שנתנו. הם ממשיכים לרוץ גם אחרי הפתיחה. */
  public Command openAndRun(double volts) {
    return runOnce(() -> {
      openRequested = true;
      setRollerVolts(volts);
    }).andThen(open());
  }

  /** פותח ומתחיל לאסוף. */
  public Command openAndStart() {
    return openAndRun(INTAKE_VOLTS);
  }

  /** סוגר את הזרוע, ורק כשהיא סגורה מכבה את הרולרים ואת האינדקסר. */
  public Command closeAndStop() {
    return runOnce(() -> openRequested = false)
        .andThen(close())
        .andThen(runOnce(this::stopRollers));
  }

  /**
   * ההיגיון של שני כפתורי ההחלפה.
   * סגור -> פותח ומפעיל בכיוון שביקשו.
   * פתוח באותו כיוון -> סוגר ומכבה (לחיצה שנייה על אותו כפתור).
   * פתוח בכיוון ההפוך -> רק מחליף כיוון, בלי לסגור.
   * מסתמך על מה שביקשנו ולא על המיקום, כדי שכדור תקוע לא יבלבל את הקוד.
   *
   * הכול נבנה פעם אחת כשהרובוט עולה, ורק התנאים נבדקים בלחיצה.
   * חשוב: בנייה תוך כדי משחק לקחה 0.3 שניות והקפיצה את זמן הלולאה.
   */
  private Command buildToggle(double volts) {
    return Commands.either(
        Commands.either(
            closeAndStop(),                        // אותו כיוון -> סוגר ומכבה
            runOnce(() -> setRollerVolts(volts)),  // כיוון הפוך -> רק מחליף
            () -> Math.signum(rollerVolts) == Math.signum(volts)
        ),
        openAndRun(volts),                         // סגור -> פותח ומפעיל
        () -> openRequested
    );
  }

  private final Command collectToggle = buildToggle(INTAKE_VOLTS);
  private final Command ejectToggle = buildToggle(EJECT_VOLTS);

  /** L2: איסוף. לחיצה פותחת ומושכת כדורים פנימה, לחיצה נוספת סוגרת. */
  public Command toggle() {
    return collectToggle;
  }

  /** R2: פליטה. אותו דבר, רק שהרולרים והאינדקסר מסתובבים הפוך. */
  public Command toggleEject() {
    return ejectToggle;
  }

  // ---------------- פימפום ----------------
  private static final double PUMP_FIRST_DEPTH_METERS = 0.1; // בפעם הראשונה נסגר 4 ס"מ
  private static final double PUMP_STEP_METERS = 0.05;        // כל פעם עוד 2 ס"מ: 4, 6, 8...
  private static final double PUMP_TOLERANCE_METERS = 0.005;  // כמה קרוב נחשב "הגיע" (5 מ"מ)
  private static final double PUMP_MOVE_TIMEOUT_SECONDS = 0.5; // תנועה מלאה ~0.9 שנ'. אם משהו חוסם - ממשיך הלאה
  // הקצוות של הפימפום. לפי המדידה: סגור לגמרי = 0.002, פתוח לגמרי = 0.524.
  // עוצרים קצת לפני, כדי לא לדחוף בעצירה המכנית ולחכות לטיימאאוט בכל פעם
  private static final double PUMP_OPEN_METERS = 0.50;
  private static final double PUMP_CLOSED_METERS = 0.03;

  /** נוסע למיקום אחד, ונגמר כשהגיע או אחרי חצי שנייה. */
  private Command pump(double meters) {
    return run(() -> setExtension(meters))
        .until(() -> Math.abs(getExtensionMeters() - meters) < PUMP_TOLERANCE_METERS)
        .withTimeout(PUMP_MOVE_TIMEOUT_SECONDS);
  }

  /**
   * פימפום שגדל: נסגר 4 ס"מ ונפתח עד הסוף, נסגר 6 ס"מ ונפתח, וכן הלאה,
   * עד שהוא נסגר לגמרי. מאז ממשיך סגור-פתוח מלא עד שעוזבים את הכפתור.
   * כשעוזבים - הזרוע נשארת פתוחה. לחבר עם whileTrue.
   * הכול נבנה פעם אחת מראש, כדי שהלחיצה לא תאט את הלולאה.
   */
  public Command pump() {
    List<Command> steps = new ArrayList<>();
    double fullDepth = PUMP_OPEN_METERS - PUMP_CLOSED_METERS;
    for (double depth = PUMP_FIRST_DEPTH_METERS; depth < fullDepth; depth += PUMP_STEP_METERS) {
      steps.add(pump(PUMP_OPEN_METERS - depth)); // נסגר קצת
      steps.add(pump(PUMP_OPEN_METERS));         // נפתח עד הסוף
    }

    Command growing = Commands.sequence(steps.toArray(new Command[0]));
    Command fullCycles = Commands.sequence(
        pump(PUMP_CLOSED_METERS),
        pump(PUMP_OPEN_METERS)
    ).repeatedly();

    // בזמן הפימפום הרולרים מסתובבים פנימה (איסוף).
    // כשעוזבים - חוזרים למה שהם עשו לפני הפימפום (למשל עומדים, או ממשיכים לאסוף)
    return runOnce(() -> {
          rollerVoltsBeforePump = rollerVolts;
          setRollerVolts(INTAKE_VOLTS);
        })
        .andThen(growing)
        .andThen(fullCycles)
        .finallyDo(() -> {
          setExtension(PUMP_OPEN_METERS);
          setRollerVolts(rollerVoltsBeforePump);
        });
  }

  /** המתח של הרולרים רגע לפני שהפימפום התחיל, כדי להחזיר אותו בסוף. */
  private double rollerVoltsBeforePump = 0.0;
}
