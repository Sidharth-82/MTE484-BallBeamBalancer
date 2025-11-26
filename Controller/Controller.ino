#include <Arduino.h>
#include "geeWhiz.h"
#include <vector>

// CONSTANTS
#define THETA_MAX 380
#define THETA_MID 433
#define THETA_MIN 493
#define STICTION_DOWN -0.18
#define STICTION_UP -0.62
#define MOTOR_POLES 6

// #define KP -20.0

// ================== Pins ==================
int MOT_PIN = A0;  // motor angle sensor
int BAL_PIN = A1;  // ball position sensor

class LowPassFilter {
  private:
    float alpha; // Smoothing factor
    float prevFilteredValue;

  public:
    LowPassFilter(float cutoffFrequency, float sampleRate) {
      float RC = 1.0f / (cutoffFrequency * 2.0f * 3.14159f);
      alpha = sampleRate / (RC + sampleRate);
      prevFilteredValue = 0.0f;
    }

    float update(float input) {
      prevFilteredValue += alpha * (input - prevFilteredValue);
      return prevFilteredValue;
    }
};

// global vars
volatile int motor = 0;
volatile int ball = 0;
float theta_ref;
float motor_error;
float y_ref;
float beam_error;
float motorVoltage = 0.0f;
unsigned long currentTime;
unsigned long startTime;
bool finished;
float kp;
double u;
double phi;
unsigned long beamTimer;
unsigned long motorTimer;
LowPassFilter motor_lpf(10.0f, 113.0f);  // 10 Hz cutoff, 113 Hz sampling
LowPassFilter beam_lpf(5.0f, 113.0f);    // 5 Hz cutoff, 113 Hz sampling



// helper function for converting voltage to radians
float pot_to_rad(float potVal) {
  float out_min = -1 * M_PI / 4;
  float out_max = M_PI / 4;
  return (potVal - THETA_MIN) * (out_max - out_min) / (THETA_MAX - THETA_MIN) + out_min;
}

//float beam_to_length
float beam_to_length(float beam) {
  float in_min = 312;
  float in_max = 702;
  float out_min = 0;
  float out_max = (41.7 - 2 * (1.27)) / 100;
  return (beam - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// saturator
void set_theta_ref(float theta) {
  if (theta > 0.7) {
    theta_ref = 0.7;
  } else if (theta < -0.7) {
    theta_ref = -0.7;
  } else {
    theta_ref = theta;
  }
}
#define MOTOR_CONTROLLER_TS 8.8
// init derived transfer function variables
const double a_1[MOTOR_POLES - 1] = { -4.282110012408542942807798681315, 13.052750164284725337446224236575, -15.730762009842892778579103324752, 8.8808809581616915443444281935634, -1.9582121966855130590522179133179 };
const double b_1[MOTOR_POLES] = { 1, -3.0204210486179579042698151170043, 3.6601324426076641391394531739062, -2.2261234134364347259929525638673, 0.68218217180705002033035956624925, -0.087919070515218967502756379381073 };

std::vector<double> e_1_history(MOTOR_POLES - 1, 0);
std::vector<double> u_1_history(MOTOR_POLES, 0);

// inserts for the shift registers
void insert_e1(double value) {
  e_1_history.insert(e_1_history.begin(), value);
  if (e_1_history.size() > MOTOR_POLES - 1) e_1_history.pop_back();
}

void insert_u1(double value) {
  u_1_history.insert(u_1_history.begin(), value);
  if (u_1_history.size() > MOTOR_POLES) u_1_history.pop_back();
}

// handling the shift registers
void motor_controller() {
  double u_temp = 0;
  // -bi * ui terms (skip b[0])
  for (int i = 1; i < MOTOR_POLES; i++) {
    u_temp -= b_1[i] * u_1_history[i - 1];
  }
  // +ai * ei terms
  for (int i = 0; i < MOTOR_POLES - 1; i++) {
    u_temp += a_1[i] * e_1_history[i];
  }
  u_temp /= b_1[0];
  u = u_temp;
}

#define BEAM_CONTROLLER_TS 440
#define BEAM_POLES 9

//WORKING SOMEHOW
const double a_2[BEAM_POLES - 1] = { -4.62154483596896, 13.3950965161966, -14.6402320858764, 8.34897149159468, -6.32733539275012, 7.63119276865443, -5.06818124585586, 1.25046202034015 };

const double b_2[BEAM_POLES] = { 1, -2.86281039266713, 3.86187784877243, -3.23889380905229, 1.80118325779768, -0.598058944466238, 0.0997442167072903, -0.0502290184251547, 0.0323321800896987 };

std::vector<double> e_2_history(BEAM_POLES - 1, 0);
std::vector<double> u_2_history(BEAM_POLES, 0);

// inserts for the shift registers
void insert_e2(double value) {
  e_2_history.insert(e_2_history.begin(), value);
  if (e_2_history.size() > BEAM_POLES - 1) e_2_history.pop_back();
}

void insert_u2(double value) {
  u_2_history.insert(u_2_history.begin(), value);
  if (u_2_history.size() > BEAM_POLES) u_2_history.pop_back();
}

float ball_stiction(float error){
  float UMAX = 0.1;
  float a = 20;
  float e = fabs(error);
  // float mag = UMAX * (1.0 - tanh(a * e));
  float mag = UMAX / (1+a*e);
  // mag = constrain(mag, 0, 0.05);
  float theta = -1*copysign(mag, error);
  if (e >= 0.1 || e <= 0.01){
    return 0;
  }
  return theta;
}


// handling the shift registers
void beam_controller() {
  float theta_temp = 0;
  // -bi * ui terms (skip b[0])
  for (int i = 1; i < BEAM_POLES; i++) {
    theta_temp -= b_2[i] * u_2_history[i - 1];
  }
  // +ai * ei terms
  for (int i = 0; i < BEAM_POLES - 1; i++) {
    theta_temp += a_2[i] * e_2_history[i];
  }
  theta_temp /= b_2[0];
  insert_u2(theta_temp);

  set_theta_ref(theta_temp+ ball_stiction(beam_error));
}

// Theta to Phi
double theta_to_sin_phi(float theta) {
  return asin(2.54 * sin(theta) / 41.7);
}



// ================== Setup ==================
void setup() {
  delay(5000);
  pinMode(A5, OUTPUT);  // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
  Serial.begin(115200);
  delay(300);

  geeWhizBegin();
  set_control_interval_ms(MOTOR_CONTROLLER_TS);
  setMotorVoltage(motorVoltage);

  delay(10);

  finished = false;

  // kp = 16.20f;
  startTime = millis();
  motorTimer = millis();
  beamTimer = millis();
  // set_theta_ref(-M_PI/4);
  y_ref = 0.1;
}

// ================== Loop ==================
void loop() {
  // allows for serial input

  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');  // Read until newline
    input.trim();                                 // Remove whitespace
    float newY = input.toFloat();                 // Convert to float (in radians)
    y_ref = newY;
    // setMotorVoltage(newTheta);
    Serial.print("New y_ref set to: ");
    Serial.println(y_ref);

    finished = false;
  }

  currentTime = millis();  // Get current time in milliseconds
  if (fabs(currentTime - beamTimer) > BEAM_CONTROLLER_TS) {
    beam_error = y_ref - beam_to_length((float)ball);
    insert_e2(beam_error);
    beam_controller();
    beamTimer = currentTime;
  }

  if (fabs(currentTime - motorTimer) > MOTOR_CONTROLLER_TS) {
    motor_error = theta_ref - pot_to_rad((float)motor);
    insert_e1(motor_error);
    motor_controller();
    insert_u1(u);
    motorTimer = currentTime;
  }

  // if (fabs(pot_to_rad((float)motor)) > M_PI/4){
  //   theta_ref = 0;
  //   finished = false;
  // }

  phi = theta_to_sin_phi(pot_to_rad(motor));



  if (theta_ref > pot_to_rad((float)motor)) {
    motorVoltage = u + STICTION_UP;
  } else {  //down
    motorVoltage = u + STICTION_DOWN;
  }
  setMotorVoltage(motorVoltage);

  if (1) {
    // print output onto coolterm (time, motor position, ball position, error, most recent u value)
    digitalWrite(A5, HIGH);  // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
    Serial.print(currentTime - startTime);
    Serial.print(",");
    Serial.print(beam_to_length((float)ball));
    Serial.print(",");
    Serial.print(pot_to_rad(motor));
    Serial.print(",");
    Serial.print(theta_ref);
    Serial.print(",");
    Serial.print(y_ref);
    Serial.print(",");
    Serial.print(motor_error);
    Serial.print(",");
    Serial.println(beam_error);
    // Serial.print(",");
    // Serial.println(u);
    digitalWrite(A5, LOW);  // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
  }
}

// ================== Control ISR ==================
void interval_control_code(void) {
  // ---- Read sensors ----
  motor = analogRead(MOT_PIN);
  ball = analogRead(BAL_PIN);

  motor = motor_lpf.update((float)motor);
  ball  = beam_lpf.update((float)ball);
}
