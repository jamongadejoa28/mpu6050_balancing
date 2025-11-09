#include <Arduino.h>
#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050.h"

// I2C 핀 정의
#define I2C_SDA_PIN 5
#define I2C_SCL_PIN 6

// MPU6050 클래스 객체 생성
MPU6050 mpu;

// 센서 데이터를 저장할 변수
int16_t ax, ay, az;
int16_t gx, gy, gz;

void setup() {
    Serial.begin(115200);
    delay(2000); // 시리얼 모니터 열 시간 확보

    // 지정된 핀으로 I2C 통신 시작
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    Serial.println("Initializing I2C devices...");
    mpu.initialize();

    // 연결 상태 확인
    Serial.println("Testing device connections...");
    if (mpu.testConnection()) {
        Serial.println("MPU6050 connection successful");
    } else {
        Serial.println("MPU6050 connection failed");
        // 이 라이브러리에서도 실패하면 센서 불량 확률이 매우 높습니다.
        while(1);
    }
}

void loop() {
    // 6축 (가속도 3축 + 자이로 3축) 데이터 읽기
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // 원시(Raw) 데이터 출력
    // 형식: a/x ay az g/x gy gz
    Serial.print("a/g:\t");
    Serial.print(ax); Serial.print("\t");
    Serial.print(ay); Serial.print("\t");
    Serial.print(az); Serial.print("\t");
    Serial.print(gx); Serial.print("\t");
    Serial.print(gy); Serial.print("\t");
    Serial.println(gz);

    delay(100); // 0.1초마다 데이터 출력
}

