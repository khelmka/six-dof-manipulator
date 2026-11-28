#include <Adafruit_PWMServoDriver.h>
#include <Wire.h>

#ifdef max
#undef max
#endif

#ifdef min
#undef min
#endif

#ifdef round
#undef round
#endif

// make sure that we do not rely on the STL
#define ETL_NO_STL
#define ETL_FORMAT_NO_FLOATING_POINT

#include "Embedded_Template_Library.h"
#include "etl/array.h"
#include "etl/memory.h"
#include "etl/print.h"
#include "etl/string_view.h"
#include "etl/utility.h"

namespace etl {
extern "C" void etl_putchar(int c) {
  Serial.write(c);
}
}  // namespace etl

/// Adafruit PWM Servo Driver
// https://github.com/adafruit/Adafruit-PWM-Servo-Driver-Library/tree/master
// Documentation:
// https://adafruit.github.io/Adafruit-PWM-Servo-Driver-Library/html/class_adafruit___p_w_m_servo_driver.html
Adafruit_PWMServoDriver pwm;

// Power Supply Module
// https://protosupplies.com/product/ywrobot-breadboard-power-supply/

// Servos: https://www.amazon.com/diymore-Aluminium-Mechanical-Robotic-Arduino/dp/B01LW0LUPT/
// Updated - MG996R micro servo motor, updated from SG90 micro servo and MG90S servos, increase the speed, tension and
// accuracy. Operating Speed - 0.17 seconds / 60 degrees (4.8 V without load); 0.13 seconds / 60 degrees (6.0 V without
// load)." Stop Torque - 13.5kg/cm (4.8 V); 15.2kg/cm (6.0 V ). 180°rotation, high torque, stable and shockproof and
// even at high speed. Metal Gear - Servo is made of Metal gear, Stable and Shock Proof,connector wire length 300mm.(PWM
// 500-2500μs) Applicable - MG996R Micro Servo for 1:10 RC car robot helicopter aircraft and suitable for most DIY
// projects. Compatible with most standard receiver connector. [500, 2500]
inline constexpr auto kPwmBaseFreq = 1000;

const int kServoDelay = 1000;

struct ServoConfiguration {
  explicit ServoConfiguration(const char* const t_name,  //
                              const int t_i2cAddress,    //
                              int t_angleInitial,        //
                              float t_angleMinimum,      //
                              float t_angleMaximum,      //
                              int t_pwmMinimum,          //
                              int t_pwmInitial,          //
                              int t_pwmMaximum)          //
      : name(t_name),                                    //
        i2cAddress(t_i2cAddress),                        //
        angleMinimum(t_angleMinimum),                    //
        angleMaximum(t_angleMaximum),                    //
        angleInitial(t_angleInitial),                    //
        pwmMinimum(t_pwmMinimum),                        //
        pwmInitial(t_pwmInitial),                        //
        pwmMaximum(t_pwmMaximum)                         //
  {}

  // name
  const char* const name;
  // what is the pin of the servo
  const int i2cAddress;

  // what is the starting configuration of the servo
  float angleInitial{};

  // min and max angles for this joint
  float angleMinimum{};
  float angleMaximum{};

  // corresponding min and max pwm frequencies for this joint
  int pwmMinimum{};
  int pwmInitial{};
  int pwmMaximum{};

  float angleCurrent{};
  int pwmCurrent{};
};

etl::array<ServoConfiguration, 6> configurations = {
    // Servo 0: Cylindrical
    ServoConfiguration{
        .name = "Servo 0 - Cylindrical",
        .i2cAddress = 0,
        .angleInitial = 0.f,
        .angleMinimum = -90.f,
        .angleMaximum = +90.f,
        .pwmMinimum = 76 + kPwmBaseFreq,
        .pwmInitial = 275 + kPwmBaseFreq,
        .pwmMaximum = 490 + kPwmBaseFreq,
    },
    // Servo 1: Cylindrical
    ServoConfiguration{
        .name = "Servo 1 - Cylindrical",
        .i2cAddress = 1,
        .angleInitial = 0.f,
        .angleMinimum = 0.f,
        .angleMaximum = 180.f,
        .pwmMinimum = 95 + kPwmBaseFreq,
        .pwmInitial = 290 + kPwmBaseFreq,
        // note: this is not a stable value...
        // tends to fail before 180 degrees is reached
        .pwmMaximum = 485 + kPwmBaseFreq,
    },
    // Servo 2: Cylindrical
    ServoConfiguration{
        .name = "Servo 2 - Cylindrical",
        .i2cAddress = 2,
        .angleInitial = 0.f,
        .angleMinimum = 90.f,
        .angleMaximum = -90.f,
        .pwmMinimum = 75 + kPwmBaseFreq,
        .pwmInitial = 250 + kPwmBaseFreq,
        .pwmMaximum = 475 + kPwmBaseFreq,
    },
    // Servo 3: Cylindrical
    ServoConfiguration{
        .name = "Servo 3 - Cylindrical",
        .i2cAddress = 3,
        .angleInitial = 90,
        .angleMinimum = 90.f,
        .angleMaximum = -90.f,
        .pwmMinimum = 90 + kPwmBaseFreq,
        .pwmInitial = 295 + kPwmBaseFreq,
        .pwmMaximum = 500 + kPwmBaseFreq,
    },
    // Servo 4: Cylindrical
    ServoConfiguration{
        .name = "Servo 4 - Cylindrical",
        .i2cAddress = 4,
        .angleInitial = 0,
        .angleMinimum = 0.f,
        .angleMaximum = 180.f,
        .pwmMinimum = 80 + kPwmBaseFreq,
        .pwmInitial = 285 + kPwmBaseFreq,
        .pwmMaximum = 490 + kPwmBaseFreq,
    },
    // Servo 5: Gripper
    ServoConfiguration{
        .name = "Servo 5 - Gripper",
        .i2cAddress = 5,
        .angleInitial = -45,
        .angleMinimum = -45.f,
        .angleMaximum = 0.f,
        .pwmMinimum = 110 + kPwmBaseFreq,
        .pwmInitial = 110 + kPwmBaseFreq,
        // grip: 210
        .pwmMaximum = 250 + kPwmBaseFreq,
    },
};

void setup() {
  // 1. Setup Serial comm
  Serial.begin(9600);
  do {
    // https://docs.arduino.cc/language-reference/en/functions/time/delay/
    delay(1000);
  } while (!Serial);

#ifdef BUILD_DEBUG
  Serial.println("Serial comm begin");
#endif

  // 2. begin pwm communication with PCA9685 breakout board
  // https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf
  if (!pwm.begin()) {
    Serial.println("Failed to initialize i2c comm with pwm module");
    for (;;) {
    }
  }

  pwm.setPWMFreq(50.f);

#ifdef BUILD_DEBUG
  Serial.println("Initialized i2c comm with pwm module");

  // 3. initialize all motors to their default positions
  for (int i{}; i < kServoCount; i++) {
    const auto& configuration = ::configurations[i];

    pwm.setPWM(configuration.i2cAddress, 0, 400);
  }

  Serial.println("initialized all motors to default positions");
#endif
}

struct Message {
  long servoIndex;
  float angle;
};

void loop() {
  if (Serial.available()) {
    const String res = Serial.readStringUntil('\n');
    etl::string_view view(res.begin(), res.end());

    if (view == etl::string_view("print", 5)) {
      for (const auto& configuration : configurations) {
#ifdef BUILD_DEBUG
        etl::println("{0: <20} angle: {1:} deg", configuration.name, (int)configuration.angleCurrent);
#endif
      }
      return;
    }

    if (view == etl::string_view("reset", 5)) {
      pwm.reset();
      Serial.println("reset");
      return;
    }

    if (view == etl::string_view("sleep", 5)) {
      pwm.sleep();
      Serial.println("sleep");
      return;
    }

    if (view == etl::string_view("wakeup", 6)) {
      pwm.wakeup();
      Serial.println("wakeup");
      return;
    }

    etl::string_view indexView;
    {
      const auto begin = view.find_first_not_of(' ');
      const auto end = view.find(',', begin);
      if (end == etl::string_view::npos) {
        return;
      }

      indexView = view.substr(begin, end - begin);
      view.remove_prefix(end + 1);
    }

    etl::string_view unitView;
    {
      const auto begin = view.find_first_not_of(' ');
      const auto end = view.find(',', begin);
      if (end == etl::string_view::npos) {
        return;
      }

      unitView = view.substr(begin, end - begin);
      view.remove_prefix(end + 1);
    }

    etl::string_view valueView;
    {
      const auto begin = view.find_first_not_of(' ');
      valueView = view.substr(begin, view.size());
    }

    // convert here
    long index{};
    {
      const auto begin = indexView.begin();
      auto end = indexView.end();
      index = ::strtol(begin, &end, 10);
    }

    enum class UnitType {
      kInvalid,
      kDeg,
      kPwm,
    } unit{};

    {
      if (unitView == etl::string_view("deg", 3)) {
        unit = UnitType::kDeg;
      } else if (unitView == etl::string_view("pwm", 3)) {
        unit = UnitType::kPwm;
      }
    }

    double value{};
    {
      const auto begin = valueView.begin();
      auto end = valueView.end();
      value = ::strtod(begin, &end);
    }

#ifdef BUILD_DEBUG
    Serial.write(indexView.data(), indexView.size());
    Serial.write(':');
    Serial.println(index);
    Serial.flush();

    Serial.write(unitView.data(), unitView.size());
    Serial.write(':');
    Serial.println((int)unit);
    Serial.flush();

    Serial.write(valueView.data(), valueView.size());
    Serial.write(':');
    Serial.println(value);
    Serial.write('\n');
    Serial.flush();
#endif

    if (index > configurations.size() || index < 0) {
#ifdef BUILD_DEBUG
      Serial.println("Bad index");
#else
      // write a single byte: NACK
      Serial.write(0x15);
#endif
    }

    auto& configuration = configurations.at(index);

    switch (unit) {
      case UnitType::kInvalid: {
#ifdef BUILD_DEBUG
        etl::println("Bad unit: {}", unitView);
#else
        // write a single byte: NACK
        Serial.write(0x15);
#endif
        break;
      }
      case UnitType::kDeg: {
        const float angleRange = configuration.angleMaximum - configuration.angleMinimum;
        const float scalar = (value - configuration.angleMinimum) / angleRange;

        const float pwmRange = configuration.pwmMaximum - configuration.pwmMinimum;
        const int result = scalar * pwmRange + configuration.pwmMinimum;

#ifdef BUILD_DEBUG
        etl::println("{} moving to angle {} deg (pwm: {}us)", configuration.name, valueView, result);
#else
        // write a single byte: ACK
        Serial.write(0x06);
#endif

        configuration.angleCurrent = value;

        pwm.setPWM(configuration.i2cAddress, kPwmBaseFreq, result);
        break;
      }
      case UnitType::kPwm: {
#ifdef BUILD_DEBUG
        etl::println("{} moving to pwm: {}us", configuration.name, valueView);
#else
        // write a single byte: ACK
        Serial.write(0x06);
#endif
        pwm.setPWM(configuration.i2cAddress, kPwmBaseFreq, value);
        break;
      }
    }
  }
}
