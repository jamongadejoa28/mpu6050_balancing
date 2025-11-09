#include <Arduino.h>
#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050.h"

// I2C 핀 정의
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

MPU6050 mpu;
int16_t ax, ay, az, gx, gy, gz;

// ----- 최종 소프트웨어 오프셋 -----
// 방금 측정한 "진짜 원시 값"의 평균을 사용합니다.
const int AX_OFFSET = 0;
const int AY_OFFSET = 0;
const int AZ_OFFSET = 0; // 16384가 아닌, 실제 측정된 평균값
const int GX_OFFSET = 0;
const int GY_OFFSET = 0;
const int GZ_OFFSET = 0;

// Z축 가속도의 목표값 (1g)
const int AZ_TARGET_1G = 16384;

void setup()
{
  Serial.begin(115200);
  delay(2000);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Serial.println("Initializing I2C devices...");
  mpu.initialize();

  Serial.println("Testing device connections...");
  if (mpu.testConnection())
  {
    Serial.println("MPU6050 connection successful");
  }
  else
  {
    Serial.println("MPU6050 connection failed");
    while (1)
      ;
  }

  // ------------------------------------
  // ▼▼▼▼▼ 하드웨어 로우패스 필터 설정 ▼▼▼▼▼
  // ------------------------------------
  Serial.println("Setting DLPF mode...");
  // 칩의 하드웨어 로우패스 필터를 활성화합니다.
  // MPU6050_DLPF_BW_5 는 5Hz 대역폭 필터로, 가장 강력한 노이즈 제거 설정 중 하나입니다.
  mpu.setDLPFMode(MPU6050_DLPF_BW_5);
  // ------------------------------------
  // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

  // 중요: 더 이상 하드웨어 오프셋 함수(set...Offset)를 호출하지 않습니다.
  // 센서는 깨끗한 0 상태를 유지해야 합니다.
  Serial.println("Reading Calibrated Data...");
}

void loop()
{
  // 1. 센서에서 원시(Raw) 데이터를 읽어옵니다.
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // 2. 소프트웨어로 오프셋을 뺍니다.
  //    (참고: int32_t를 사용하여 계산 중 오버플로우 방지)
  long ax_cal = ax - AX_OFFSET;
  long ay_cal = ay - AY_OFFSET;
  // Z축은 목표값(1g)에서 얼마나 떨어져 있는지 확인합니다.
  long az_cal_from_1g = az - AZ_OFFSET;
  long gx_cal = gx - GX_OFFSET;
  long gy_cal = gy - GY_OFFSET;
  long gz_cal = gz - GZ_OFFSET;

  // 3. 보정된 데이터를 출력합니다.
  //    이제 모든 값이 0 근처에서 안정적으로 나와야 합니다.
  Serial.print("Calibrated a/g:\t");
  Serial.print(ax_cal);
  Serial.print("\t");
  Serial.print(ay_cal);
  Serial.print("\t");
  Serial.print(az_cal_from_1g);
  Serial.print("\t"); // (이 값도 0 근처여야 함)
  Serial.print(gx_cal);
  Serial.print("\t");
  Serial.print(gy_cal);
  Serial.print("\t");
  Serial.println(gz_cal);

  delay(100);
}