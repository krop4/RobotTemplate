// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {
  /** Creates a new shooter. */
  //הכאן של המנועים:
  private static final CANBus CAN_BUS = new CANBus("subsystems");

  //הID של המנועים
  private static final int MOTOR_ID_R1 = 40;
  private static final int MOTOR_ID_R2 = 41;
  private static final int MOTOR_ID_L1 = 42;
  private static final int MOTOR_ID_L2 = 43;
  
  private final TalonFX motorR1 = new TalonFX(MOTOR_ID_R1, CAN_BUS);
  private final TalonFX motorR2 = new TalonFX(MOTOR_ID_R2, CAN_BUS);
  private final TalonFX motorL1 = new TalonFX(MOTOR_ID_L1, CAN_BUS);
  private final TalonFX motorL2 = new TalonFX(MOTOR_ID_L2, CAN_BUS);

  // ערכים שאפשר לשנות מהדשבורד בזמן שהרובוט עובד, בלי להעלות קוד.
  // המספרים כאן הם רק ההתחלה: אחרי כל העלאה או הפעלה מחדש הם חוזרים לכאן
  private static final String TARGET_KEY = "Shooter/Target RPS";
  private static final String READY_KEY = "Shooter/Ready %";
  private static final double DEFAULT_TARGET_RPS = 70;
  private static final double DEFAULT_READY_PERCENT = 93; // מתחילים לירות ב-90% מהמהירות

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0);

  private double allMotorsSpeed;

  public ShooterSubsystem() {
    // ערכי התחלה, צריך לכוונן ברובוט. משנה רק את Slot0 ולא נוגע בשאר הגדרות המנוע
    Slot0Configs gains = new Slot0Configs().withKV(0.12).withKP(0.1);

    // הגבלת זרם מהמצבר, כדי שהמתח לא יקרוס כשהירי מאיץ (היו brownouts עד 6.3V).
    // 60A לכל מנוע כל הזמן (גם ה-"lower limit" 60, כדי שלא ירד אחרי שנייה)
    CurrentLimitsConfigs limits = new CurrentLimitsConfigs()
        .withSupplyCurrentLimit(60)
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLowerLimit(60);

    for (TalonFX motor : new TalonFX[] {motorR1, motorR2, motorL1, motorL2}) {
      motor.getConfigurator().apply(gains);
      motor.getConfigurator().apply(limits);
    }

    // שם את הערכים בדשבורד. אם כבר יש שם ערך - לא דורס אותו
    SmartDashboard.setDefaultNumber(TARGET_KEY, DEFAULT_TARGET_RPS);
    SmartDashboard.setDefaultNumber(READY_KEY, DEFAULT_READY_PERCENT);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    allMotorsSpeed = (motorL1.get() + motorL2.get() + motorR1.get() + motorR2.get())/4;

    // המהירות האמיתית של כל מנוע, כדי לראות בדשבורד אם הם מגיעים ליעד
    SmartDashboard.putNumber("Shooter/R1 RPS", motorR1.getVelocity().getValueAsDouble());
    SmartDashboard.putNumber("Shooter/R2 RPS", motorR2.getVelocity().getValueAsDouble());
    SmartDashboard.putNumber("Shooter/L1 RPS", motorL1.getVelocity().getValueAsDouble());
    SmartDashboard.putNumber("Shooter/L2 RPS", motorL2.getVelocity().getValueAsDouble());
  }

  /** מהירות היעד, כמו שכתובה עכשיו בדשבורד. */
  public double getTargetRps(){
    return SmartDashboard.getNumber(TARGET_KEY, DEFAULT_TARGET_RPS);
  }

  public void setSpeed(double speed){
    motorR1.set(speed);
    motorR2.set(speed);
    motorL1.set(speed * -1);
    motorL2.set(speed * -1);
  }

  /** מסובב את הירי במהירות קבועה (סיבובי מנוע לשנייה). צד שמאל מסתובב הפוך. */
  public void setVelocity(double rps){
    motorR1.setControl(velocityRequest.withVelocity(rps));
    motorR2.setControl(velocityRequest.withVelocity(rps));
    motorL1.setControl(velocityRequest.withVelocity(-rps));
    motorL2.setControl(velocityRequest.withVelocity(-rps));
  }

  // אם כל ארבעת המנועים הגיעו בערך למהירות: לפחות "Ready %" מהיעד (ברירת מחדל 90%)
  public boolean atVelocity(double rps){
    double minRps = Math.abs(rps) * SmartDashboard.getNumber(READY_KEY, DEFAULT_READY_PERCENT) / 100.0;
    return isFastEnough(motorR1, minRps) && isFastEnough(motorR2, minRps)
        && isFastEnough(motorL1, minRps) && isFastEnough(motorL2, minRps);
  }

  // בודק גודל בלי סימן, כי צד שמאל מסתובב במינוס
  private boolean isFastEnough(TalonFX motor, double minRps){
    return Math.abs(motor.getVelocity().getValueAsDouble()) >= minRps;
  }

  public void stop(){
    motorR1.set(0);
    motorR2.set(0);
    motorL1.set(0);
    motorL2.set(0);
  }

  public double getSpeedAllMotors(){
    return allMotorsSpeed;
  }

  public double getMotorR1(){
    return motorR1.get();
  }
  public double getMotorR2(){
    return motorR2.get();
  }
  public double getMotorL1(){
    return motorL1.get();
  }
  public double getMotorL2(){
    return motorL2.get();
  }
}
