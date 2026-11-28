
#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <math.h>

// ==========================================
// General Variables
// ==========================================

SemaphoreHandle_t i2cMutex;

portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;

bool systemOK = true;

// ==========================================
// Task 1 Variables - VL53L1X
// ==========================================

VL53L1X sensor;

#define FILTER_SIZE 5

uint16_t distance = 0;
uint16_t distanceBuffer[FILTER_SIZE] = {0};

uint32_t distanceSum = 0;

int bufferIndex = 0;
int sampleCount = 0;

bool sensorStatus = false;
bool dataValid = false;

const uint16_t MIN_DISTANCE = 500;

// ==========================================
// Task 2 Variables - MPU6500
// ==========================================

#define MPU_ADDRESS 0x68

int16_t ax, ay, az;
int16_t gx, gy, gz;

float accX, accY, accZ;
float gyroX, gyroY, gyroZ;

float gyroOffsetX = 0;
float gyroOffsetY = 0;
float gyroOffsetZ = 0;

float shib = 0;
float shibAcc = 0;

unsigned long lastTime = 0;
unsigned long now = 0;

float dt = 0;

bool mpuValid = false;

const float MAX_SHIB = 12.0;

// ==========================================
// Task 4 Variables - LED
// ==========================================

#define LED_PIN 4

// ==========================================
// Task 1 Functions - VL53L1X
// ==========================================

void setupDistanceSensor()
{
    sensor.setTimeout(500);

    if (!sensor.init())
    {
        Serial.println("VL53L1X initialization failed!");
        sensorStatus = false;
        return;
    }

    sensor.setMeasurementTimingBudget(50000);
    sensor.startContinuous(50);

    sensorStatus = true;

    Serial.println("VL53L1X initialized!");
}

void updateFilter(uint16_t newDistance)
{
    if (sampleCount == FILTER_SIZE)
    {
        distanceSum -= distanceBuffer[bufferIndex];
    }
    else
    {
        sampleCount++;
    }

    distanceBuffer[bufferIndex] = newDistance;
    distanceSum += newDistance;

    bufferIndex++;

    if (bufferIndex >= FILTER_SIZE)
    {
        bufferIndex = 0;
    }

    portENTER_CRITICAL(&sharedMux);
    distance = distanceSum / sampleCount;
    portEXIT_CRITICAL(&sharedMux);
}

void readDistance()
{
    if (!sensorStatus)
    {
        portENTER_CRITICAL(&sharedMux);
        dataValid = false;
        portEXIT_CRITICAL(&sharedMux);

        return;
    }

    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) != pdTRUE)
    {
        return;
    }

    uint16_t newDistance = sensor.read();

    bool timeout = sensor.timeoutOccurred();

    xSemaphoreGive(i2cMutex);

    if (timeout)
    {
        portENTER_CRITICAL(&sharedMux);
        dataValid = false;
        portEXIT_CRITICAL(&sharedMux);

        Serial.println("Sensor timeout!");

        return;
    }

    updateFilter(newDistance);

    portENTER_CRITICAL(&sharedMux);
    dataValid = true;
    portEXIT_CRITICAL(&sharedMux);
}

void Task1(void *parameter)
{
    while (1)
    {
        readDistance();

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ==========================================
// Task 2 Functions - MPU6500
// ==========================================

int16_t readInt16()
{
    uint8_t highByte = Wire.read();
    uint8_t lowByte = Wire.read();

    return (int16_t)((uint16_t(highByte) << 8) | lowByte);
}

void setupMPU()
{
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1C);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1B);
    Wire.write(0x00);
    Wire.endTransmission();

    delay(100);
}

bool readMPU()
{
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) != pdTRUE)
    {
        return false;
    }

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x3B);
    Wire.endTransmission(false);

    if (Wire.requestFrom(MPU_ADDRESS, 14) != 14)
    {
        xSemaphoreGive(i2cMutex);
        return false;
    }

    ax = readInt16();
    ay = readInt16();
    az = readInt16();

    readInt16();

    gx = readInt16();
    gy = readInt16();
    gz = readInt16();

    xSemaphoreGive(i2cMutex);

    return true;
}

bool calibrateGyro()
{
    int32_t sumX = 0;
    int32_t sumY = 0;
    int32_t sumZ = 0;

    const int samples = 1000;

    int count = 0;

    Serial.println("Keep MPU stationary...");

    delay(1000);

    for (int i = 0; i < samples; i++)
    {
        if (readMPU())
        {
            sumX += gx;
            sumY += gy;
            sumZ += gz;

            count++;
        }

        delay(2);
    }

    if (count < 900)
    {
        Serial.println("Calibration failed!");
        return false;
    }

    gyroOffsetX = (float)sumX / count;
    gyroOffsetY = (float)sumY / count;
    gyroOffsetZ = (float)sumZ / count;

    Serial.println("Calibration completed!");

    return true;
}

void convertMPU()
{
    accX = ax / 16384.0;
    accY = ay / 16384.0;
    accZ = az / 16384.0;

    gyroX = (gx - gyroOffsetX) / 131.0;
    gyroY = (gy - gyroOffsetY) / 131.0;
    gyroZ = (gz - gyroOffsetZ) / 131.0;
}

void calculateAccTilt()
{
    float magnitude = sqrt(
        accX * accX +
        accY * accY +
        accZ * accZ
    );

    if (magnitude > 0.01)
    {
        float ratio = accZ / magnitude;

        ratio = constrain(ratio, -1.0, 1.0);

        shibAcc = acos(ratio) * 180.0 / PI;
    }
}

void calculateShib()
{
    float gyroRate = 0;

    float horizontal = sqrt(
        accX * accX +
        accY * accY
    );

    if (horizontal > 0.001)
    {
        gyroRate = (accX * gyroY - accY * gyroX) / horizontal;
    }

    float newShib =
        0.98 * (shib + gyroRate * dt) +
        0.02 * shibAcc;

    newShib = constrain(newShib, 0.0, 180.0);

    portENTER_CRITICAL(&sharedMux);

    shib = newShib;
    mpuValid = true;

    portEXIT_CRITICAL(&sharedMux);
}

void Task2(void *parameter)
{
    while (1)
    {
        if (readMPU())
        {
            now = micros();

            dt = (now - lastTime) / 1000000.0;

            lastTime = now;

            convertMPU();

            calculateAccTilt();

            calculateShib();
        }
        else
        {
            portENTER_CRITICAL(&sharedMux);

            mpuValid = false;

            portEXIT_CRITICAL(&sharedMux);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ==========================================
// Task 3 - System Evaluation
// ==========================================

void Task3(void *parameter)
{
    unsigned long lastPrint = 0;

    while (1)
    {
        uint16_t currentDistance;
        float currentShib;

        bool currentDataValid;
        bool currentMpuValid;

        portENTER_CRITICAL(&sharedMux);

        currentDistance = distance;
        currentShib = shib;

        currentDataValid = dataValid;
        currentMpuValid = mpuValid;

        portEXIT_CRITICAL(&sharedMux);

        bool newSystemOK;

        if (!currentDataValid || !currentMpuValid)
        {
            newSystemOK = true;
        }
        else
        {
            newSystemOK =
                (currentDistance > MIN_DISTANCE &&
                 currentShib < MAX_SHIB);
        }

        portENTER_CRITICAL(&sharedMux);

        systemOK = newSystemOK;

        portEXIT_CRITICAL(&sharedMux);

        // Display Information

        if (millis() - lastPrint >= 500)
        {
            Serial.print("System Status: ");

            if (newSystemOK)
            {
                Serial.println("OK");
            }
            else
            {
                Serial.println("NOT OK");
            }

            Serial.print("Distance: ");
            Serial.print(currentDistance);
            Serial.println(" mm");

            Serial.print("Tilt: ");
            Serial.print(currentShib);
            Serial.println(" degrees");

            Serial.println("--------------------");

            lastPrint = millis();
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ==========================================
// Task 4 - LED Control
// ==========================================

void Task4(void *parameter)
{
    while (1)
    {
        bool currentSystemOK;

        portENTER_CRITICAL(&sharedMux);

        currentSystemOK = systemOK;

        portEXIT_CRITICAL(&sharedMux);

        digitalWrite(
            LED_PIN,
            currentSystemOK ? LOW : HIGH
        );

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ==========================================
// Setup
// ==========================================

void setup()
{
    Serial.begin(115200);

    Wire.begin(8, 9);

    i2cMutex = xSemaphoreCreateMutex();

    if (i2cMutex == NULL)
    {
        Serial.println("Mutex creation failed!");

        while (1)
        {
            delay(1000);
        }
    }

    pinMode(LED_PIN, OUTPUT);

    digitalWrite(LED_PIN, LOW);

    setupDistanceSensor();

    setupMPU();

    calibrateGyro();

    lastTime = micros();

    xTaskCreate(
        Task1,
        "DistanceTask",
        4096,
        NULL,
        1,
        NULL
    );

    xTaskCreate(
        Task2,
        "MPUTask",
        4096,
        NULL,
        1,
        NULL
    );

    xTaskCreate(
        Task3,
        "SystemTask",
        4096,
        NULL,
        1,
        NULL
    );

    xTaskCreate(
        Task4,
        "LEDTask",
        2048,
        NULL,
        1,
        NULL
    );
}

// ==========================================
// Main Loop
// ==========================================

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}


