#include <ESP32Servo.h>

Servo s1, s2, s3, s4, s5, s6; // initialises the servos

// sets base theta values to 90
float t1 = 90;
float t2 = 90;
float t3 = 90;
float t4 = 90;

float theta1Adj = 90;
float theta2Adj = 90;
float theta3Adj = 90;
float theta4Adj = 90;

String incomingData = "";

const int STOP_PIN = 32; // assigns the stop button to digital pin 32
bool stopped = false;
bool writtenFlag = false;

int fkToServo(float angleFK) { // function to shift servo angles by 90 to account for mismatch between GUI and servos
  int servoAngle = angleFK + 90;

  servoAngle = constrain(servoAngle, 0, 180);

  return servoAngle;
}

void setup() {

  // begins serial at baud rate 115200
  Serial.begin(115200);
  
  // attaches all servos to their corresponding pin
  s1.attach(13,500,2400);
  s2.attach(12,500,2400);
  s3.attach(17,500,2400);
  s4.attach(27,500,2400);
  s5.attach(26, 500, 2400);
  s6.attach(25, 500, 2400);

  pinMode(STOP_PIN, INPUT_PULLUP);  

}

void loop() {
  if (digitalRead(STOP_PIN) == LOW) { // checks whether the stop button has been pressed
    stopped = true;

    // if stop button pressed, detach all servos
    s1.detach();
    s2.detach();
    s3.detach();
    s4.detach();
    s5.detach();
    s6.detach();

    Serial.println("EMERGENCY STOP");

    while(true); 
  }

  if (Serial.available()) { // checks whether there is any incoming data from the serial

    incomingData = Serial.readStringUntil('\n');

    sscanf(incomingData.c_str(),
           "%f,%f,%f,%f",
           &t1,&t2,&t3,&t4);

    theta1Adj = fkToServo(t1);
    theta2Adj = fkToServo(t2);
    theta3Adj = fkToServo(t3);
    theta4Adj = fkToServo(t4);

    if (!writtenFlag) writtenFlag = true; 

  }

  if (writtenFlag) { // checks whether data has been received and translated

    // writes the servo values to the servos with s2 and s4 being subtracted from 180 to account for the direction
    s1.write(theta1Adj);
    s2.write(180-theta2Adj);
    s3.write(theta3Adj);
    s4.write(180-theta4Adj);

  }

  delay(20);

}

