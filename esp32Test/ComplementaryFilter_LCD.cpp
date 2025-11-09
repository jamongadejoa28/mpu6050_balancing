#include <LGFX_eco19.hpp> // ST7789 LCD (LovyanGFX) - 사용자 지정 헤더
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <cmath> // atan2, sqrt, pow 함수 사용

// --- I2C 핀 ---
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

// --- MPU6050 ---
MPU6050 mpu;
int16_t ax, ay, az, gx, gy, gz; // 원시 데이터 변수

// --- 소프트웨어 오프셋 (사용자가 측정한 최종 평균값) ---
const int AX_OFFSET = 258;
const int AY_OFFSET = -309;
const int AZ_OFFSET = 570;
const int GX_OFFSET = 128;
const int GY_OFFSET = 357;
const int GZ_OFFSET = -97;

// --- 상보 필터 (Complementary Filter) 변수 ---
float pitch = 0; // Y축 회전 (앞/뒤)
float roll = 0;  // X축 회전 (좌/우)
unsigned long lastTime = 0;
float dt = 0; // delta time (시간 변화량)

// --- LCD 설정 ---
static LGFX lcd;
#define TFT_BLACK 0x000000
#define TFT_WHITE 0xFFFFFF
#define TFT_BLUE 0x0000FF

// --- 사각형 로직 ---
const int RECT_SIZE = 10;
int rectX = 0;
int rectY = 0;
int centerX = 0;
int centerY = 0;

void setup()
{
  delay(1000);
  Serial.begin(115200);
  delay(1000); // 전원 안정화 대기
  Serial.println("\n< MPU6050 Raw + 상보 필터 + LCD 시작 >");

  // --- I2C 초기화 ---
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  Serial.println("I2C 버스 초기화 완료.");

  // --- LCD 초기화 ---
  lcd.init();
  lcd.setRotation(1); // 320(w) x 170(h)
  lcd.fillScreen(TFT_BLACK);
  centerX = lcd.width() / 2;  // 160
  centerY = lcd.height() / 2; // 85
  rectX = centerX;
  rectY = centerY;
  Serial.printf("스크린 중앙: %d, %d\n", centerX, centerY);

  // --- MPU6050 초기화 (DMP 사용 안함) ---
  Serial.println("MPU6050 초기화 중...");
  mpu.initialize();
  if (!mpu.testConnection())
  {
    Serial.println("MPU6050 연결 실패");
    lcd.drawString("MPU6050 Fail", 20, 20);
    while (true)
      delay(1);
  }
  Serial.println("MPU6050 연결 성공");

  // 하드웨어 노이즈 필터 설정 (DLPF)
  Serial.println("DLPF 모드 설정 중...");
  mpu.setDLPFMode(MPU6050_DLPF_BW_5); // 5Hz 로우패스 필터 (강력한 노이즈 제거)

  // 중요: DMP 관련 함수(dmpInitialize, CalibrateAccel 등)는
  // 절대 호출하지 않습니다.

  // 초기 사각형 그리기 (정중앙)
  lcd.fillRect(rectX - RECT_SIZE / 2, rectY - RECT_SIZE / 2, RECT_SIZE, RECT_SIZE, TFT_BLUE);

  // 시간 초기화
  lastTime = micros();
}

void loop()
{
  // --- 1. 시간 변화량(dt) 계산 ---
  unsigned long currentTime = micros();
  dt = (currentTime - lastTime) / 1000000.0; // 초 단위로 변환
  lastTime = currentTime;

  // --- 2. MPU6050 원시 값 읽기 ---
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // --- 3. 소프트웨어 오프셋 적용 ---
  float ax_cal = ax - AX_OFFSET;
  float ay_cal = ay - AY_OFFSET;
  float az_cal = az - AZ_OFFSET;
  float gx_cal = gx - GX_OFFSET;
  float gy_cal = gy - GY_OFFSET;
  // gz_cal은 밸런싱에 필요 없으므로 계산 생략

  // --- 4. 상보 필터 계산 ---

  // 자이로 값 (각속도) -> 각도 (Degree)로 변환
  // MPU6050 기본 감도 (FS_SEL=0): 131 LSB/dps (초당 131만큼 변하면 1도)
  float gyro_pitch_rate = gy_cal / 131.0; // Y축 자이로가 Pitch
  float gyro_roll_rate = gx_cal / 131.0;  // X축 자이로가 Roll

  // 가속도 값 -> 각도 (Degree)로 변환
  // atan2를 사용하여 X, Y, Z축을 모두 고려한 각도 계산
  // 
  float accel_roll_angle = atan2(-ay_cal, sqrt(pow(ax_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);
  float accel_pitch_angle = atan2(-ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);

  // 상보 필터 (98% 자이로 + 2% 가속도계)
  // 자이로: 빠른 반응 (각속도 적분)
  // 가속도계: 느린 보정 (중력 기준 0점 보정)
  pitch = 0.98 * (pitch + gyro_pitch_rate * dt) + 0.02 * (accel_pitch_angle);
  roll = 0.98 * (roll + gyro_roll_rate * dt) + 0.02 * (accel_roll_angle);

  // --- 5. 사각형 위치 계산 ---
  // (각도(Degree)를 픽셀로 매핑, 감도(scaling)는 3으로 설정. 예: 10도 -> 30픽셀)
  int newX = centerX + (int)(roll * 1.5);  // Roll(좌우) -> X축
  int newY = centerY - (int)(pitch * 1.5); // Pitch(앞뒤) -> Y축

  // 화면 경계 내로 제한
  newX = constrain(newX, RECT_SIZE / 2, lcd.width() - (RECT_SIZE / 2 + 1));
  newY = constrain(newY, RECT_SIZE / 2, lcd.height() - (RECT_SIZE / 2 + 1));

  // --- 6. 디스플레이 업데이트 ---
  if (newX != rectX || newY != rectY)
  {
    // 이전 위치 지우기
    lcd.fillRect(rectX - RECT_SIZE / 2, rectY - RECT_SIZE / 2, RECT_SIZE, RECT_SIZE, TFT_BLACK);

    // 좌표 업데이트
    rectX = newX;
    rectY = newY;

    // 새 위치 그리기
    lcd.fillRect(rectX - RECT_SIZE / 2, rectY - RECT_SIZE / 2, RECT_SIZE, RECT_SIZE, TFT_BLUE);
  }

  // (디버깅용 시리얼 출력 - 필요시 주석 해제)
  Serial.print("Pitch(Y): ");
  Serial.print(pitch);
  Serial.print("\t Roll(X): ");
  Serial.println(roll);

  // 루프 지연 (상보 필터 주기를 100Hz(10ms) 정도로 유지)
  delay(10);
}