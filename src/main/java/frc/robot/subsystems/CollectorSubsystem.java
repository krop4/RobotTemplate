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

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * מערכת האיסוף: זרוע ליניארית שנפתחת החוצה, ובסופה רולרים שמכניסים כדורים.
 */
public class CollectorSubsystem extends SubsystemBase {

  // ---------------- CAN ----------------
  // TODO: לשים כאן את מספרי ה-CAN האמיתיים (לבדוק ב-Phoenix Tuner X)
  private static final int EXTEND_MOTOR_ID = 9;   // המנוע שפותח/סוגר את הזרוע
  private static final int ROLLER_MOTOR_ID = 10;  // המנוע של הרולרים
  private static final CANBus CAN_BUS = CANBus.roboRIO(); // אם המנועים על ה-CANivore - להחליף

  // ---------------- יחס העברה של הזרוע ----------------
  // פלנטרי 5:1 -> גלגלי שיניים 40:40 -> פולי 18:42 -> גלגל שיניים 36 שיניים DP 10 על מסילה
  private static final double GEAR_REDUCTION = 5.0 * (40.0 / 40.0) * (42.0 / 18.0); // = 11.667 סיבובי מנוע לסיבוב גלגל
  private static final double PINION_PITCH_DIAMETER_METERS = (36.0 / 10.0) * 0.0254;  // קוטר: 3.6 אינץ' = 0.09144 מ'
  private static final double METERS_PER_PINION_ROTATION = Math.PI * PINION_PITCH_DIAMETER_METERS; // היקף: 0.2873 מ'
  /** כמה סיבובי מנוע = מטר אחד של תזוזה (40.61). */
  private static final double MOTOR_ROTATIONS_PER_METER = GEAR_REDUCTION / METERS_PER_PINION_ROTATION;

  // ---------------- גבולות הזרוע (במטרים) ----------------
  public static final double FULL_TRAVEL_METERS = 0.5226040819; // כל התזוזה של המסילה
  public static final double MAX_EXTENSION_METERS = 0.51; // עוצרים בערך 1 ס"מ לפני הקצה
  public static final double MIN_EXTENSION_METERS = 0.0;  // סגור לגמרי

  // ---------------- מתח לרולרים ----------------
  private static final double INTAKE_VOLTS = 8.0;  // הכנסת כדורים
  private static final double EJECT_VOLTS = -6.0;  // הוצאת כדורים

  private final TalonFX extendMotor = new TalonFX(EXTEND_MOTOR_ID, CAN_BUS);
  private final TalonFX rollerMotor = new TalonFX(ROLLER_MOTOR_ID, CAN_BUS);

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
    extendConfig.Slot0.kV = 4.9;  // מתח לכל 1 מ'/ש' (12V חלקי ~2.46 מ'/ש' מקסימום)
    extendConfig.Slot0.kP = 10;   // מתח לכל מטר של טעות במיקום
    extendConfig.Slot0.kD = 0;

    // בטיחות בזמן בדיקות: אף פעם לא יותר מ-6V (~50% כוח)
    extendConfig.Voltage.PeakForwardVoltage = 6;
    extendConfig.Voltage.PeakReverseVoltage = -6;
    // Motion Magic: מהירות מקסימלית 1 מ'/ש' ותאוצה 3 מ'/ש²
    extendConfig.MotionMagic.MotionMagicCruiseVelocity = 1.0;
    extendConfig.MotionMagic.MotionMagicAcceleration = 3.0;

    extendMotor.getConfigurator().apply(extendConfig); // שולח את ההגדרות למנוע

    // מאפס את המיקום ל-0. חשוב: הזרוע חייבת להיות סגורה לגמרי כשהרובוט נדלק!
    extendMotor.setPosition(0);

    // ===== הגדרות מנוע הרולרים =====
    TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
    rollerConfig.CurrentLimits.StatorCurrentLimit = 40;
    rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    // Coast = הרולרים ממשיכים להסתובב חופשי כשעוצרים
    rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    rollerMotor.getConfigurator().apply(rollerConfig);
  }

  @Override
  public void periodic() {
    // רץ 50 פעם בשנייה - מציג נתונים ב-SmartDashboard
    SmartDashboard.putNumber("Collector/extension (m)", getExtensionMeters());
    SmartDashboard.putNumber("Collector/roller volts", rollerMotor.getMotorVoltage().getValueAsDouble());
  }

  // ---------------- פעולות בסיסיות ----------------

  /** מזיז את הזרוע למיקום במטרים (לא יותר מהגבולות). */
  public void setExtension(double meters) {
    double safe = Math.max(MIN_EXTENSION_METERS, Math.min(MAX_EXTENSION_METERS, meters));
    extendMotor.setControl(extendRequest.withPosition(safe));
  }

  /** כמה הזרוע פתוחה עכשיו, במטרים. */
  public double getExtensionMeters() {
    return extendMotor.getPosition().getValueAsDouble();
  }

  /** האם הזרוע הגיעה למיקום (בטווח של 1 ס"מ). */
  public boolean atExtension(double meters) {
    return Math.abs(getExtensionMeters() - meters) < 0.01;
  }

  public void setRollerVolts(double volts) {
    rollerMotor.setControl(rollerRequest.withOutput(volts));
  }

  public void stopRollers() {
    setRollerVolts(0);
  }

  // ---------------- פקודות (לחבר לכפתורים) ----------------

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

  /** פותח את הזרוע עד הסוף (הפקודה נגמרת כשהיא מגיעה). */
  public Command open() {
    return run(() -> setExtension(MAX_EXTENSION_METERS))
        .until(() -> atExtension(MAX_EXTENSION_METERS));
  }

  /** סוגר את הזרוע עד הסוף (הפקודה נגמרת כשהיא מגיעה). */
  public Command close() {
    return run(() -> setExtension(MIN_EXTENSION_METERS))
        .until(() -> atExtension(MIN_EXTENSION_METERS));
  }
}
