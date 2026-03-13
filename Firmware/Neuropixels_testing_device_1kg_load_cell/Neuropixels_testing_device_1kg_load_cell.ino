#include "TeensyStep.h"
#include <Encoder.h>
//#include <Wire.h>
//#include <Adafruit_GFX.h>
//#include <Adafruit_SSD1306.h>
#include <Bounce.h>
#include "HX711.h"

// HX711 circuit wiring
const int LOADCELL_DOUT_PIN = 22;
const int LOADCELL_SCK_PIN = 23;

HX711 load_cell;

const int Fmax = 9810000; // Fmax to compress in uNewtons in a 100 g load cell
float F = 0;
float d = 0;
const float um_step = 0.625;
const float N_load_cell = 4.9245; 
const int Zero_error = -61779; 

int steps_s = 160; // 16 steps/s = 10 um/s ----- 160 steps/s = 100 um/s ....
//int steps_s = mm_to_step(160); // speed in mm/s


Encoder knob(10, 11);
const int encoder_SW = 13;
Bounce pushbutton = Bounce(encoder_SW, 10);  // 10 ms debounce
bool state = 0;

Stepper My(6, 7);       // STEP pin: 7, DIR pin: 6  // The stepper class encapsulates the physical properties of a stepper motor like pin numbers of the STEP and DIR signals, speed and acceleration of the motor.
Stepper Mx(3, 4); 
StepControl step_controller;    // The StepControl class is used to synchronously move up to 10 motors to their target positions.
RotateControl rotate_controller; // The RotateControl class is used to synchronously rotate up to 10 motors.
int speed_ = 0;

int steps;

const int MS1 = 8;
const int MS2 = 9;
const int MS3 = 10;
const int Enable = 2;
const int Enable_2 = 5;

// limit switches
const int LSW1 = 15;
const int LSW2 = 14;

//Direction
bool dir = true;

void setup()
{
  pinMode(MS1, OUTPUT);    // set the MS1, MS2, MS3 and Enable as an outputs
  pinMode(MS2, OUTPUT);
  pinMode(MS3, OUTPUT);
  pinMode(Enable, OUTPUT);

  pinMode(3, OUTPUT);    // set the MS1, MS2, MS3 and Enable as an outputs
  pinMode(4, OUTPUT);
  pinMode(6, OUTPUT);
  pinMode(7, OUTPUT);

  digitalWrite(MS1, HIGH); // sets the digital pin MS1, MS2, MS3 to HIGH
  digitalWrite(MS2, HIGH);
  digitalWrite(MS3, HIGH);
  digitalWrite(Enable, LOW); 
  digitalWrite(Enable_2, LOW); 
  
  // Set the motor max acceleration
  My.setMaxSpeed(3000)   // stp/s^2
      .setAcceleration(3000)   // stp/s^2    
      .setInverseRotation(false);

  // Set the motor max acceleration
  Mx.setMaxSpeed(50000)   // stp/s^2
      .setAcceleration(30000)   // stp/s^2    
      .setInverseRotation(false);
  
  pinMode(LSW1, INPUT_PULLUP);
  pinMode(LSW2, INPUT_PULLUP);
  pinMode(encoder_SW, INPUT_PULLUP);
  
  Serial.begin(56000);
  load_cell.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);

  // HOMING

  while (digitalRead(LSW1) == HIGH)
  {
    TurnCounterClockwise();
  }
  delay(1000);

  while (digitalRead(LSW2) == HIGH)
  {
    TurnCounterClockwise_2();
  }
  delay(1000);

}

void loop() 
{ 

 // Move horizontal motor in testing position
 float x = 50;
 Mx.setTargetAbs(mm_to_step(x));
 step_controller.move(Mx);

 // Move Probe in testing position
 float y = 10;
 My.setTargetAbs(mm_to_step_2(y));
 step_controller.move(My);

 // While the system does not exceed the maximum force of the load cell F=(0.1 kg * 9.81 m/s^2)= 0.98 N = 981000 uN
 
 while ((N_load_cell*((load_cell.read()-Zero_error)*-1)) < Fmax)
  {
     //F = N_load_cell*load_cell.read();
     Mx.setMaxSpeed(steps_s)
     .setInverseRotation(true);
     rotate_controller.rotateAsync(Mx);
     //Serial.print("DATA,TIME,");
     Serial.print(um_step*Mx.getPosition());
     //Serial.print(",");
     Serial.print(" ");
     Serial.println((N_load_cell*((load_cell.read()-Zero_error)*-1))); // Force in uN
  }
  
   rotate_controller.stop();

   
//   Serial.print("DATA,TIME,");
//   Serial.print(pump.getPosition());
//   Serial.print(",");
//   Serial.println(load_cell.read());

    // Serial.print("DATA,TIME,");
    // Serial.print(um_step*pump.getPosition());
    // Serial.print(",");
     
     
     //Serial.println(load_cell.read());
     Serial.println(N_load_cell*(load_cell.read()-Zero_error)); // Force in uN

}

// Function to get the steps from the mm Vertical axis
int mm_to_step (float mm) 
{
  int steps;
  steps = mm*1600;// 1600 steps per mm
  return steps;
}

// Function to get the steps from the mm Horizontal axis
int mm_to_step_2 (float mm)
{
  int steps;
  steps = mm*3600;// 1600 steps per mm
  return steps;
}


// Function to get the mm from the steps
float step_to_mm (int steps)
{
  float mm;
  mm = steps*0.000625; // 6.25 e-4 mm per step
  return mm;
}


//void OLED_display()
//{   
//    display.clearDisplay();
//    display.setTextColor(WHITE);        // Draw white text
//    display.setCursor(0, 0);
//    display.setTextSize(2);
//    display.print(F("MSTPump"));
//    display.setTextSize(1);
//    display.println();
//    display.println();
//    display.print(F("Flow rate selected:"));
//    display.println();
//    display.setTextSize(1);
//    display.print((knob.read()/2)*linear_resolution*60);
//    display.setTextSize(1);
//    display.println  (F(" uL/min"));
//    display.print(F("Flow rate dispensed:"));
//    display.println();
//    display.print(rotate_controller.getCurrentSpeed()*linear_resolution*60); 
//    display.println  (F(" uL/min"));
//    display.setTextSize(1);
//    display.print(F("Volume:"));
//    display.print(int(Volume));
//    display.setTextSize(1);
//    display.println(F(" uL"));
//    display.display(); 
//}

void read_pushbutton()
{
    if (pushbutton.update()) 
    {
      if (pushbutton.fallingEdge()) 
      {
        state = !state;
      }
    } 
}

void TurnCounterClockwise ()
{
   digitalWrite(7,0);
   digitalWrite(6,HIGH);
   delayMicroseconds(100);
   digitalWrite(6,LOW);
   delayMicroseconds(100);
}

void TurnCounterClockwise_2 ()
{
   digitalWrite(4,0);
   digitalWrite(3,HIGH);
   delayMicroseconds(100);
   digitalWrite(3,LOW);
   delayMicroseconds(100);
}
