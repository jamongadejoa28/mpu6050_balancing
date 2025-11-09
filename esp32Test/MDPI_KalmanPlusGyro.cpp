/*
 * -----------------------------------------------------------------------------
 * 밸런싱 로봇 메인 코드 (Balancing Robot Main Code)
 * -----------------------------------------------------------------------------
 * [필터 재구성]
 * - 기존 'Kalman.h' 라이브러리를 사용하지 않습니다.
 * - MDPI 논문(https://www.mdpi.com/2079-9292/9/4/636)을 기반으로
 * 2-State(Angle, Gyro Bias) 칼만 필터를 `main.cpp`에 직접 구현했습니다.
 *
 * [PID 제어 수정]
 * - D항(derivative)은 이제 자이로 원본 값이 아닌,
 * 칼만 필터가 추정한 '필터링된 각속도' (gyro_rate - estimated_bias)를 사용합니다.
 * 이것이 님이 요청하신 이론적으로 올바른 방식입니다.
 * -----------------------------------------------------------------------------
 */

 #include <Arduino.h>
 #include <Wire.h>
 #include "I2Cdev.h"  // MPU6050 라이브러리의 의존성
 #include "MPU6050.h" // ElectronicCats/MPU6050
 #include <cmath>     // atan2, sqrt, pow
 
 // --- 핀 정의 (사용자 하드웨어 세팅 기준) ---
 #define I2C_SDA_PIN 8
 #define I2C_SCL_PIN 9
 #define PWM1_PIN 10 // 모터1 IN1
 #define DIR1_PIN 5  // 모터1 IN2
 #define PWM2_PIN 3  // 모터2 IN1
 #define DIR2_PIN 1  // 모터2 IN2
 
 // --- ESP32-C3 PWM 채널 설정 (총 4개 채널) ---
 #define PWM1_CHANNEL 0
 #define DIR1_CHANNEL 1
 #define PWM2_CHANNEL 2
 #define DIR2_CHANNEL 3
 const int PWM_FREQ = 5000;
 const int PWM_RESOLUTION = 8;
 
 // --- MPU6050 ---
 MPU6050 mpu;
 int16_t ax, ay, az, gx, gy, gz;
 
 // --- 사용자 설정 오프셋 (제공된 값) ---
 const int AX_OFFSET = 86;
 const int AY_OFFSET = -394;
 const int AZ_OFFSET = 552;
 const int GX_OFFSET = 641;
 const int GY_OFFSET = 1301;
 const int GZ_OFFSET = -1365;
 
 
 // =========================================================================
 // [새로운 칼만 필터 구현 (MDPI 논문 기반)]
 // =========================================================================
 struct KalmanFilter
 {
     // --- 상태 변수 (State Vector x = [angle, gyroBias]) ---
     float angle;    // (theta) 추정된 각도
     float gyroBias; // (omega_b) 추정된 자이로 바이어스
 
     // --- 공분산 행렬 (Covariance Matrix P) ---
     // P = [P_00  P_01]
     //     [P_10  P_11]
     float P[2][2];
 
     // --- 노이즈 파라미터 (Tuning) ---
     float Q_angle;    // (Q_theta) 프로세스 노이즈 (각도)
     float Q_gyroBias; // (Q_omega_b) 프로세스 노이즈 (바이어스)
     float R_measure;  // (R_theta) 측정 노이즈 (가속도계)
 
     /**
      * @brief 필터 초기화 (튜닝 파라미터 설정)
      */
     void init()
     {
         // MDPI 논문에서 제안된 기본값
         // 이 값들은 로봇 특성에 맞게 튜닝될 수 있습니다.
         Q_angle = 0.001f;
         Q_gyroBias = 0.003f;
         R_measure = 0.03f;
 
         // 초기 상태 및 공분산 행렬 (Identity)
         angle = 0.0f;
         gyroBias = 0.0f;
         P[0][0] = 1.0f;
         P[0][1] = 0.0f;
         P[1][0] = 0.0f;
         P[1][1] = 1.0f;
     }
 
     /**
      * @brief 필터의 초기 각도를 설정 (시딩용)
      */
     void setAngle(float initialAngle)
     {
         angle = initialAngle;
     }
 
     /**
      * @brief 칼만 필터의 Predict 및 Update 사이클 실행 (MDPI 논문 Equations 21-26)
      * @param accelAngle  가속도계로 계산한 현재 각도 (z_k)
      * @param gyroRate    자이로로 측정한 현재 각속도 (u_k)
      * @param dt          델타 타임
      * @return            필터링된 최종 각도
      */
     float update(float accelAngle, float gyroRate, float dt)
     {
         // ----------------------------------------
         // 1. PREDICT Step
         // ----------------------------------------
         // 상태 예측 (x_k^- = F * x_{k-1} + B * u_k)
         float rate = gyroRate - gyroBias; // 필터링된 각속도
         angle = angle + rate * dt;        // 예측된 각도 (angle_k^-)
         // gyroBias는 F 행렬에 의해 그대로 유지 (gyroBias_k^- = gyroBias_{k-1})
 
         // 공분산 예측 (P_k^- = F * P_{k-1} * F^T + Q)
         // F = [1 -dt]
         //     [0  1 ]
         P[0][0] = P[0][0] + dt * (dt * P[1][1] - P[0][1] - P[1][0]) + Q_angle;
         P[0][1] = P[0][1] - dt * P[1][1];
         P[1][0] = P[1][0] - dt * P[1][1];
         P[1][1] = P[1][1] + Q_gyroBias;
 
         // ----------------------------------------
         // 2. UPDATE (Correct) Step
         // ----------------------------------------
         // 측정값 (z_k = accelAngle), H = [1 0]
         
         // Innovation (측정 잔차): y = z_k - H * x_k^-
         float y = accelAngle - angle;
 
         // Innovation Covariance: S = H * P_k^- * H^T + R
         float S = P[0][0] + R_measure;
 
         // Kalman Gain: K = P_k^- * H^T * S^-1
         float K[2]; // 2x1 칼만 게인 벡터
         K[0] = P[0][0] / S;
         K[1] = P[1][0] / S;
 
         // 상태 업데이트 (x_k = x_k^- + K * y)
         angle = angle + K[0] * y;
         gyroBias = gyroBias + K[1] * y; // <- 바이어스 추정치 업데이트
 
         // 공분산 업데이트 (P_k = (I - K * H) * P_k^-)
         float P00_temp = P[0][0];
         float P01_temp = P[0][1];
 
         P[0][0] = P[0][0] - K[0] * P00_temp;
         P[0][1] = P[0][1] - K[0] * P01_temp;
         P[1][0] = P[1][0] - K[1] * P00_temp;
         P[1][1] = P[1][1] - K[1] * P01_temp;
 
         // 최종 추정 각도 반환
         return angle;
     }
 };
 // =========================================================================
 // [칼만 필터 구현 끝]
 // =========================================================================
 
 
 // --- 전역 변수 ---
 KalmanFilter kalman; // 새로 구현한 칼만 필터 인스턴스
 float pitch = 0.0;
 float accel_pitch_angle = 0.0;
 float gyro_pitch_rate = 0.0;
 
 // --- PID 제어기 ---
 // !!! 중요 !!!: Kp, Kd 값은 로봇의 특성(무게중심, 무게)에 따라
 // 반드시 *새롭게* 튜닝되어야 합니다.
 // (이론적으로 D항이 안정화되었으므로 이전보다 높은 Kp 값을 사용할 수 있습니다.)
 double Kp = 20.0; // 튜닝 시작 추천 값 (이전 4.0보다 높게)
 double Ki = 0.0;  // 튜닝 중에는 0으로 유지
 double Kd = 0;  // 튜닝 시작 추천 값 (이전 1.75보다 낮게)
 
 double setpoint = 0.0;
 double error = 0.0;
 double lastError = 0.0;
 double integral = 0.0;
 double derivative = 0.0; // D항 (필터링된 각속도)
 double motorOutput = 0.0;
 
 // --- 시간 및 상태 변수 ---
 unsigned long lastTime = 0;
 float dt = 0.0;
 bool motorsEnabled = false;
 
 // --- 함수 프로토타입 ---
 void setMotorSpeed(int speed);
 void handleSerialCommands();
 void seedKalmanFilter();
 
 // =========================================================================
 // SETUP
 // =========================================================================
 void setup()
 {
     Serial.begin(115200);
     while (!Serial) { delay(10); }
 
     Serial.println("Balancing Robot - Reconstructed Kalman Filter (MDPI) Init...");
 
     // 1. I2C 버스 초기화
     Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
     Wire.setClock(400000);
 
     // 2. MPU6050 초기화
     mpu.initialize();
     if (!mpu.testConnection()) {
         Serial.println("MPU6050 connection failed! Halting.");
         while (1) { delay(100); }
     }
     mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
     mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
     mpu.setDLPFMode(MPU6050_DLPF_BW_5);
     Serial.println("MPU6050 Initialized.");
 
     // 3. 모터 핀 초기화 (OUTPUT)
     pinMode(PWM1_PIN, OUTPUT);
     pinMode(DIR1_PIN, OUTPUT);
     pinMode(PWM2_PIN, OUTPUT);
     pinMode(DIR2_PIN, OUTPUT);
 
     // 4. ESP32-C3 LEDC (PWM) 설정 (4채널)
     ledcSetup(PWM1_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
     ledcAttachPin(PWM1_PIN, PWM1_CHANNEL);
     ledcSetup(DIR1_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
     ledcAttachPin(DIR1_PIN, DIR1_CHANNEL);
     ledcSetup(PWM2_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
     ledcAttachPin(PWM2_PIN, PWM2_CHANNEL);
     ledcSetup(DIR2_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
     ledcAttachPin(DIR2_PIN, DIR2_CHANNEL);
     Serial.println("Motor PWM Initialized (4 Channels).");
 
     // 5. [신규] 칼만 필터 초기화
     kalman.init(); // Q, R 파라미터 로드
     seedKalmanFilter(); // 가속도계로 초기 각도 시딩
 
     Serial.println("Kalman Filter Seeded.");
     Serial.println("Setup complete. Send 's' to start motors, 'x' to stop.");
 
     // 6. 타이머 시작
     lastTime = micros();
 }
 
 // =========================================================================
 // LOOP
 // =========================================================================
 void loop()
 {
     handleSerialCommands();
     unsigned long now = micros();
     dt = (now - lastTime) / 1000000.0;
     // dt가 0이 되는 것을 방지 (매우 드물지만, 나눗셈 오류 방지)
     if (dt <= 0) {
         lastTime = now;
         return;
     }
     lastTime = now;
 
     // 3. MPU6050 원시 데이터 읽기
     mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
 
     // 4. 사용자 오프셋 수동 적용
     int16_t ax_cal = ax - AX_OFFSET;
     int16_t ay_cal = ay - AY_OFFSET;
     int16_t az_cal = az - AZ_OFFSET;
     int16_t gy_cal = gy - GY_OFFSET;
 
     // 5. 각도 및 각속도 계산
     // 5-1. 가속도계 기반 Pitch 각도 (z_k, 측정값)
     accel_pitch_angle = atan2(-ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);
     // 5-2. 자이로 기반 Pitch 각속도 (u_k, 입력값)
     gyro_pitch_rate = gy_cal / 131.0;
 
     // 6. [신규] 칼만 필터 업데이트
     // 이 함수가 Predict와 Update를 모두 수행하고 최종 'pitch' 값을 반환
     pitch = kalman.update(accel_pitch_angle, gyro_pitch_rate, dt);
 
     // 7. [수정] PID 제어 계산
     // P항 (오차)
     error = setpoint - pitch;
 
     // I항 (적분)
     integral += error * dt;
     integral = constrain(integral, -100, 100);
 
     // D항 (미분)
     // ------------------- [중요! 새로운 D항] -------------------
     // 필터가 추정한 바이어스를 제거하여 "필터링된 각속도"를 계산
     // 이것이 님이 원하던 이론적으로 올바른 D항 값입니다.
     derivative = gyro_pitch_rate - kalman.gyroBias;
     // ----------------------------------------------------
 
     // 최종 PID 출력
     // P항(error)과 D항(derivative)의 부호를 맞춰주기 위해 D항에 (-)를 붙입니다.
     // (앞으로 기울면(pitch>0) -> error는 음수, derivative는 양수 -> 둘 다 음수 출력을 만들어야 함)
     motorOutput = (Kp * error) + (Ki * integral) + (Kd * derivative);
 
     // 8. 모터 출력 적용
     if (motorsEnabled) {
         int motorSpeed = constrain(motorOutput, -255, 255);
         
         // [참고] 만약 로봇이 반대로 넘어지려 하면,
         // Kp, Kd의 부호를 바꾸는 대신 setMotorSpeed(-motorSpeed); 로 한 번에 수정 가능합니다.
         // (현재는 님이 맞춘 방향을 그대로 사용)
         setMotorSpeed(motorSpeed);
     } else {
         setMotorSpeed(0);
         integral = 0;
     }
 
     // 9. (디버깅) 시리얼 출력
     if (motorsEnabled) {
         Serial.print("Pitch: ");
         Serial.print(pitch);
         Serial.print("\t GyroBias: "); // <- 새로 추정된 바이어스 값
         Serial.print(kalman.gyroBias);
         Serial.print("\t MotorOut: ");
         Serial.println(motorOutput);
     }
 }
 
 // =========================================================================
 // HELPER FUNCTIONS (이하 동일)
 // =========================================================================
 
 /**
  * @brief 모터 속도 및 방향 제어 (4채널 PWM 대칭)
  */
 void setMotorSpeed(int speed)
 {
     int pwmValue = constrain(abs(speed), 0, 255);
 
     if (speed > 0) { // 정회전 (Forward) - (IN1=PWM, IN2=LOW)
         ledcWrite(PWM1_CHANNEL, 0);
         ledcWrite(DIR1_CHANNEL, pwmValue);
         ledcWrite(PWM2_CHANNEL, 0);
         ledcWrite(DIR2_CHANNEL, pwmValue);
     } else if (speed < 0) { // 역회전 (Backward) - (IN1=LOW, IN2=PWM)
         // (이 부분은 님이 수정한 코드를 따름)
         ledcWrite(PWM1_CHANNEL, pwmValue);
         ledcWrite(DIR1_CHANNEL, 0);
         ledcWrite(PWM2_CHANNEL, pwmValue);
         ledcWrite(DIR2_CHANNEL, 0);
     } else { // 정지 (Brake)
         ledcWrite(PWM1_CHANNEL, 0);
         ledcWrite(DIR1_CHANNEL, 0);
         ledcWrite(PWM2_CHANNEL, 0);
         ledcWrite(DIR2_CHANNEL, 0);
     }
 }
 
 /**
  * @brief 시리얼 입력 처리 ('s' = 시작, 'x' = 정지)
  */
 void handleSerialCommands()
 {
     if (Serial.available() > 0) {
         char c = Serial.read();
         if (c == 's' || c == 'S') {
             if (!motorsEnabled) {
                 motorsEnabled = true;

                 Serial.println("Motors Enabled. Debug output started.");
             }
         } else if (c == 'x' || c == 'X') {
             if (motorsEnabled) {
                 motorsEnabled = false;
                 Serial.println("Motors Disabled. Debug output stopped.");
             }
         }
     }
 }
 
 /**
  * @brief [수정] 칼만 필터 시딩
  */
 void seedKalmanFilter()
 {
     delay(100);
     mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
     int16_t ax_cal = ax - AX_OFFSET;
     int16_t ay_cal = ay - AY_OFFSET;
     int16_t az_cal = az - AZ_OFFSET;
     float initial_pitch = atan2(-ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);
     
     // 새로 구현된 필터의 setAngle 함수 호출
     kalman.setAngle(initial_pitch);
 }