#pragma once
#include <Arduino.h>

// --- Enums ---

enum class Motor     { LEFT, RIGHT };
enum class Direction { FWD, BACK, STOP };

// --- Pin Map ---

constexpr uint8_t MOTOR_PIN[2][2] = {
  //  FWD  BACK
  {  11,  10 },  // Motor::LEFT
  {  13,  12 },  // Motor::RIGHT
};

// --- Low-level motor control ---

void setMotor(Motor motor, Direction dir) {
  uint8_t pinFwd  = MOTOR_PIN[(int)motor][0];
  uint8_t pinBack = MOTOR_PIN[(int)motor][1];

  switch (dir) {
    case Direction::FWD:  digitalWrite(pinFwd, HIGH); digitalWrite(pinBack, LOW);  break;
    case Direction::BACK: digitalWrite(pinFwd, LOW);  digitalWrite(pinBack, HIGH); break;
    case Direction::STOP: digitalWrite(pinFwd, HIGH); digitalWrite(pinBack, HIGH); break;
  }
}

// --- High-level movement ---

void initMotors() {
  for (int m = 0; m < 2; m++) {
    for (int d = 0; d < 2; d++) {
      pinMode(MOTOR_PIN[m][d], OUTPUT);
      digitalWrite(MOTOR_PIN[m][d], HIGH);
    }
  }
}

void stopMotors()   { setMotor(Motor::LEFT, Direction::STOP); setMotor(Motor::RIGHT, Direction::STOP); }
void moveForward()  { setMotor(Motor::LEFT, Direction::FWD);  setMotor(Motor::RIGHT, Direction::FWD);  }
void moveBackward() { setMotor(Motor::LEFT, Direction::BACK); setMotor(Motor::RIGHT, Direction::BACK); }
void turnLeft()     { setMotor(Motor::LEFT, Direction::BACK); setMotor(Motor::RIGHT, Direction::FWD);  }
void turnRight()    { setMotor(Motor::LEFT, Direction::FWD);  setMotor(Motor::RIGHT, Direction::BACK); }

// --- Payload ---

typedef struct {
  int up, down, left, right;
} struct_message;

void handleMovement(const struct_message &payload) {
  bool up    = !payload.up;
  bool down  = !payload.down;
  bool left  = !payload.left;
  bool right = !payload.right;

  if      (up   && left)  { setMotor(Motor::RIGHT, Direction::FWD);  setMotor(Motor::LEFT,  Direction::STOP); }
  else if (up   && right) { setMotor(Motor::LEFT,  Direction::FWD);  setMotor(Motor::RIGHT, Direction::STOP); }
  else if (down && left)  { setMotor(Motor::RIGHT, Direction::BACK); setMotor(Motor::LEFT,  Direction::STOP); }
  else if (down && right) { setMotor(Motor::LEFT,  Direction::BACK); setMotor(Motor::RIGHT, Direction::STOP); }
  else if (up)    { moveForward();  }
  else if (down)  { moveBackward(); }
  else if (left)  { turnLeft();     }
  else if (right) { turnRight();    }
  else            { stopMotors();   }
}
