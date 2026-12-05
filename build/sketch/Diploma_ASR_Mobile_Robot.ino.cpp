#include <Arduino.h>
#line 1 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiMulti.h>
#include <FastBot.h> // Використовуємо FastBot (перша версія, як у вашому прикладі)

// ========== Піни камери AI Thinker ==========
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// ========== UART ==========
#define SERIAL_BAUD 115200

// ========== Параметри розпізнавання ==========
#define SCAN_ROW_RATIO 0.60
#define LINE_THRESHOLD 120
#define IMAGE_WIDTH 320
#define IMAGE_HEIGHT 240
#define CENTER_X (IMAGE_WIDTH / 2)

// ===== Надійність =====
#define MIN_DARK_PIXELS 30
#define MAX_GAP_PIXELS 30
#define DEAD_ZONE 40
#define MAX_JUMP_PER_FRAME 150

// ========== Керування ==========
#define BASE_SPEED 255
#define KP 3.0f
#define MAX_STEER 250
#define LOST_SPEED_FACTOR 1.0f

// ========== Прапорці ==========
#define DEBUG_MODE true
#define SEND_TO_UART2 true
#define PRINT_RAW_ROW false

// ========== перемикач вибору режиму ==========
// Підключіть перемикач між GPIO14 та GND, внутрішній pull-up.
// HIGH = увімкнено (режим WiFi + Telegram OTA), LOW = вимкнено (режим слідування за лінією).
#define MODE_SWITCH_PIN 14

// ========== список WiFi ==========
struct WifiCredential
{
    const char *ssid;
    const char *password;
};

WifiCredential wifiList[] = {
    {"Ingener_Technology", ""},
    {"Xiaomi 14T", "12345678"}};
const int WIFI_COUNT = sizeof(wifiList) / sizeof(wifiList[0]);

// ========== конфігурація Telegram (FastBot) ==========
#define BOT_TOKEN "8922314597:AAG6JylczWgR6wZUgqlDDCHK7T-YQ7AfLLg"
#define ALLOWED_CHAT_ID "1031379571"

FastBot bot(BOT_TOKEN); // Створення об'єкта FastBot

// ========== Черга між ядрами (режим вимкнено) ==========
typedef struct
{
    int linePos;
    int darkCount;
    bool lineFound;
} LineData;

QueueHandle_t lineQueue;

// ========== Стан (доступний лише в Core 1) ==========
static int prevLinePos = CENTER_X;
static int lastKnownDirection = 0;

// ========== змінна режиму при старті ==========
bool bootMode = false;

// ========== Функція сканування рядка ==========
#line 92 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
bool isCompactGroup(uint8_t *row, int maxGap, int minPixels, int &outDarkCount);
#line 118 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void cameraTask(void *pvParameters);
#line 172 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void setupLineFollowerMode();
#line 235 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void newMsg(FB_msg &msg);
#line 272 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void setupWifiOtaMode();
#line 312 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void setup();
#line 336 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void loop();
#line 92 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
bool isCompactGroup(uint8_t *row, int maxGap, int minPixels, int &outDarkCount)
{
    int count = 0;
    int lastDark = -1;
    int maxGapSeen = 0;
    for (int x = 0; x < IMAGE_WIDTH; x++)
    {
        if (row[x] < LINE_THRESHOLD)
        {
            count++;
            if (lastDark >= 0)
            {
                int gap = x - lastDark;
                if (gap > maxGapSeen)
                    maxGapSeen = gap;
            }
            lastDark = x;
        }
    }
    outDarkCount = count;
    if (count < minPixels)
        return false;
    return (maxGapSeen <= maxGap);
}

// ========== Завдання Core 0 (режим вимкнено) ==========
void cameraTask(void *pvParameters)
{
    for (;;)
    {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        int scanRow = (int)(IMAGE_HEIGHT * SCAN_ROW_RATIO);
        uint8_t *rowPtr = fb->buf + (scanRow * IMAGE_WIDTH);

        long weightedSum = 0;
        long weightSum = 0;
        int darkPixelCount = 0;

        for (int x = 0; x < IMAGE_WIDTH; x++)
        {
            uint8_t pixel = rowPtr[x];
            if (pixel < LINE_THRESHOLD)
            {
                int w = 255 - pixel;
                weightedSum += (long)x * w;
                weightSum += w;
                darkPixelCount++;
            }
        }

        int dummyDark = 0;
        bool lineFound = isCompactGroup(rowPtr, MAX_GAP_PIXELS, MIN_DARK_PIXELS, dummyDark);

        LineData data;
        data.lineFound = lineFound;
        data.darkCount = darkPixelCount;
        if (lineFound && weightSum > 0)
            data.linePos = (int)lroundf((float)weightedSum / (float)weightSum);
        else
            data.linePos = CENTER_X;

        if (xQueueSend(lineQueue, &data, 0) != pdTRUE)
        {
            LineData old;
            xQueueReceive(lineQueue, &old, 0);
            xQueueSend(lineQueue, &data, 0);
        }

        esp_camera_fb_return(fb);
        vTaskDelay(1);
    }
}

// ========== ініціалізація режиму вимкнено (оригінальна логіка) ==========
void setupLineFollowerMode()
{
    Serial.println("[MODE] Line Follower (switch OFF)");

    // Ініціалізація камери
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        Serial.printf("[ERROR] Camera init failed: 0x%x\n", err);
        return;
    }
    Serial.println("[OK] Camera initialized (GRAYSCALE QVGA)");

    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL)
    {
        s->set_vflip(s, 1);
        s->set_hmirror(s, 1);
        Serial.println("[OK] Frame rotated 180°");
    }

    Serial2.begin(SERIAL_BAUD, SERIAL_8N1, -1, 13);
    Serial.println("[OK] UART2 ready on GPIO13 (TX)");

    lineQueue = xQueueCreate(2, sizeof(LineData));
    if (lineQueue == NULL)
    {
        Serial.println("[ERROR] Queue creation failed!");
        return;
    }

    xTaskCreatePinnedToCore(cameraTask, "CameraTask", 4096, NULL, 2, NULL, 0);
    Serial.println("[OK] Camera task pinned to Core 0");
}

// ========== Функція зворотного виклику FastBot ==========
// Викликається бібліотекою при отриманні нового повідомлення
void newMsg(FB_msg &msg)
{
    // Логування отриманого повідомлення
    Serial.println("\n========================================");
    Serial.print("📩 Отримано: ");
    Serial.println(msg.text);
    Serial.print("🆔 Від: ");
    Serial.println(msg.chatID);
    Serial.println("========================================\n");

    // Перевірка авторизації (якщо ID не співпадає - ігноруємо)
    if (msg.chatID != ALLOWED_CHAT_ID)
    {
        Serial.println("[TG] Неавторизований користувач.");
        return;
    }

    // ---- OTA (Over-The-Air) оновлення прошивки ----
    // Якщо надіслано файл .bin, бібліотека FastBot автоматично встановить прапорець msg.OTA
    if (msg.OTA)
    {
        Serial.println("[OTA] Отримано файл оновлення. Починаю процес...");
        bot.sendMessage("Починаю завантаження прошивки...", msg.chatID);
        bot.update(); // Запускаємо процес оновлення (як у вашому прикладі)
    }

    // ---- Обробка текстових команд ----
    if (msg.text == "/start")
    {
        String welcome = "ESP32 OTA Bot (FastBot) готовий.\n";
        welcome += "Ваш ID: " + msg.chatID + "\n";
        welcome += "Надішліть файл .bin для оновлення.";
        bot.sendMessage(welcome, msg.chatID);
    }
}

// ========== ініціалізація режиму увімкнено (WiFi + Telegram OTA) ==========
void setupWifiOtaMode()
{
    Serial.println("[MODE] WiFi + Telegram OTA (switch ON)");

    // Ініціалізація WiFiMulti
    WiFi.mode(WIFI_STA);
    WiFiMulti wifiMulti;

    // Автоматичне додавання всіх точок доступу з масиву
    Serial.printf("[WiFi] Configured %d networks\n", WIFI_COUNT);
    for (int i = 0; i < WIFI_COUNT; i++)
    {
        wifiMulti.addAP(wifiList[i].ssid, wifiList[i].password);
        Serial.printf("  - %s\n", wifiList[i].ssid);
    }

    // Підключення до найсильнішого сигналу
    Serial.print("[WiFi] Connecting...");
    if (wifiMulti.run(10000) == WL_CONNECTED)
    {
        Serial.printf("\n[WiFi] Connected to: %s\n", WiFi.SSID().c_str());
        Serial.printf("[WiFi] IP: %s\n", WiFi.localIP().toString().c_str());
        Serial.printf("[WiFi] RSSI: %d dBm\n", WiFi.RSSI());
    }
    else
    {
        Serial.println("\n[WiFi] Connection failed! Restarting in 5s...");
        delay(5000);
        ESP.restart();
    }

    // Налаштування FastBot
    bot.attach(newMsg); // Прив'язуємо обробник повідомлень (як у вашому прикладі)
    delay(1000);

    Serial.println("[TG] FastBot ready, waiting for messages...");
    bot.sendMessage("🤖 Робот увімкнено. Режим: WiFi + OTA", ALLOWED_CHAT_ID);
}

// ========== setup ==========
void setup()
{
    Serial.begin(115200);
    delay(500);

    // Зчитування стану перемикача при старті (фіксація режиму)
    pinMode(MODE_SWITCH_PIN, INPUT_PULLUP);
    bootMode = (digitalRead(MODE_SWITCH_PIN) == HIGH); // HIGH = увімкнено = режим WiFi

    Serial.println("==========================================");
    Serial.printf(" ESP32 Boot Mode: %s\n", bootMode ? "WiFi + Telegram OTA" : "Line Follower");
    Serial.println("==========================================");

    if (bootMode)
    {
        setupWifiOtaMode();
    }
    else
    {
        setupLineFollowerMode();
    }
}

// ========== loop ==========
void loop()
{
    // Перевірка зміни перемикача: якщо стан відрізняється від зафіксованого при старті — перезавантаження
    bool currentSwitch = (digitalRead(MODE_SWITCH_PIN) == HIGH);
    if (currentSwitch != bootMode)
    {
        Serial.println("[SWITCH] Mode changed, restarting...");
        delay(200);
        ESP.restart();
    }

    if (bootMode)
    {
        // ========== Режим WiFi + Telegram OTA ==========
        bot.tick(); // Обов'язково для отримання повідомлень
        delay(10);
    }
    else
    {
        // ========== Режим слідування за лінією (оригінальна логіка без змін) ==========
        static uint32_t frameCounter = 0;
        static uint32_t lastTime = 0;

        LineData data;
        if (xQueueReceive(lineQueue, &data, pdMS_TO_TICKS(100)) != pdTRUE)
        {
            return;
        }

        frameCounter++;
        uint32_t now = millis();

        int rawLinePos = data.linePos;
        if (data.lineFound)
        {
            int delta = rawLinePos - prevLinePos;
            if (delta > MAX_JUMP_PER_FRAME)
                delta = MAX_JUMP_PER_FRAME;
            if (delta < -MAX_JUMP_PER_FRAME)
                delta = -MAX_JUMP_PER_FRAME;
            rawLinePos = prevLinePos + delta;
            prevLinePos = rawLinePos;
        }

        int error = 0;
        int direction = 0;

        if (data.lineFound)
        {
            error = rawLinePos - CENTER_X;
            if (abs(error) < DEAD_ZONE)
            {
                error = 0;
                direction = 0;
            }
            else if (error < 0)
                direction = -1;
            else
                direction = 1;
            lastKnownDirection = direction;
        }
        else
        {
            direction = lastKnownDirection;
            error = lastKnownDirection * CENTER_X;
        }

        int steer = 0;
        int leftSpeed, rightSpeed;

        if (data.lineFound)
        {
            steer = (int)lroundf(error * KP);
            steer = constrain(steer, -MAX_STEER, MAX_STEER);
            leftSpeed = BASE_SPEED - steer;
            rightSpeed = BASE_SPEED + steer;
            leftSpeed = constrain(leftSpeed, -255, 255);
            rightSpeed = constrain(rightSpeed, -255, 255);
        }
        else
        {
            int searchSpeed = (int)(BASE_SPEED * LOST_SPEED_FACTOR);
            if (lastKnownDirection > 0)
            {
                leftSpeed = -searchSpeed + 150;
                rightSpeed = searchSpeed;
            }
            else if (lastKnownDirection < 0)
            {
                leftSpeed = searchSpeed;
                rightSpeed = -searchSpeed + 150;
            }
            else
            {
                leftSpeed = 0;
                rightSpeed = 0;
            }
        }

        if (DEBUG_MODE)
        {
            const char *dirStr = data.lineFound ? (direction == -1 ? "LEFT   " : direction == 1 ? "RIGHT  "
                                                                                                : "STRAIGHT")
                                                : "LOST   ";
            Serial.printf("[%lu] LINE:%3d DIR:%s ERR:%+4d L:%+4d R:%+4d DARK:%3d\n",
                          frameCounter, data.lineFound ? rawLinePos : -1, dirStr,
                          data.lineFound ? error : 0, leftSpeed, rightSpeed, data.darkCount);

            if (frameCounter % 20 == 0)
            {
                float fps = (lastTime > 0) ? 20000.0f / (now - lastTime) : 0;
                lastTime = now;
                Serial.printf("  [STATS] FPS:%.1f\n", fps);
            }
        }

        if (SEND_TO_UART2)
        {
            uint8_t packet[6] = {0xAA, 0x55,
                                 (uint8_t)((leftSpeed >> 8) & 0xFF), (uint8_t)(leftSpeed & 0xFF),
                                 (uint8_t)((rightSpeed >> 8) & 0xFF), (uint8_t)(rightSpeed & 0xFF)};
            Serial2.write(packet, 6);
        }
    }
}
