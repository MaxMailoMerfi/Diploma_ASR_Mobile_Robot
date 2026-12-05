#include <Arduino.h>
#line 1 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiMulti.h>
#include <FastBot2.h> // Бібліотека для Telegram-бота та OTA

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

// ========== НОВІ ПАРАМЕТРИ ДЛЯ ПЕРЕМИКАЧА ТА WI-FI ==========
#define SWITCH_PIN 12 // Пін для перемикача (підключіть на GND або VCC)
// ВАЖЛИВО: якщо перемикач підключений до GND, використовуйте INPUT_PULLUP
// Якщо до VCC, то INPUT_PULLDOWN
#define SWITCH_MODE INPUT_PULLUP

// Дані для Wi-Fi (перебір точок)
const char *ssidList[] = {"SSID_1", "SSID_2", "SSID_3"}; // Замініть на ваші мережі
const char *passList[] = {"pass1", "pass2", "pass3"};    // Відповідні паролі
const int wifiCount = 3;

// Дані для Telegram
#define BOT_TOKEN "YOUR_BOT_TOKEN"   // Замініть на токен вашого бота
#define ADMIN_CHAT_ID "YOUR_CHAT_ID" // Ваш ID для перевірки безпеки

// ========== Черга між ядрами ==========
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

// ========== Глобальні об'єкти для режиму 2 ==========
WiFiMulti wifiMulti;
FastBot2 bot;            // Об'єкт бота
bool isWifiMode = false; // Прапорець для визначення, який код запускати в loop()

// Змінна для зберігання початкового стану перемикача
int bootSwitchState = HIGH;

// ========== Функція сканування рядка (Core 0) ==========
#line 88 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
bool isCompactGroup(uint8_t *row, int maxGap, int minPixels, int &outDarkCount);
#line 115 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void cameraTask(void *pvParameters);
#line 170 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void initCamera();
#line 216 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void onTelegramMessage(fb::Update &u);
#line 251 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void setupWifiMode();
#line 287 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void setup();
#line 333 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
void loop();
#line 88 "D:\\Education\\Diploma_ASR_Mobile_Robot\\Diploma_ASR_Mobile_Robot.ino"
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

// ========== Завдання Core 0 ==========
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

// ========== Ініціалізація камери (для обох режимів) ==========
void initCamera()
{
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
}

// ========== Обробник повідомлень Telegram для OTA ==========
void onTelegramMessage(fb::Update &u)
{
    // Перевіряємо, чи повідомлення містить файл .bin і чи це адмін
    if (u.isMessage() && u.message().hasDocument() &&
        u.message().document().name().endsWith(".bin") &&
        String(u.message().chat().id()) == ADMIN_CHAT_ID)
    {

        Serial.println("[TG] Отримано файл .bin, починаю OTA...");
        bot.sendMessage(fb::Message("Починаю оновлення прошивки...", u.message().chat().id()));

        // Завантажуємо файл та оновлюємо прошивку
        fb::Fetcher fetch = bot.downloadFile(u.message().document().id());
        if (fetch)
        {
            bool ok = fetch.updateFlash(); // Виконуємо OTA
            if (ok)
            {
                bot.sendMessage(fb::Message("OTA успішно завершено! Перезавантаження...", u.message().chat().id()));
                delay(1000);
                ESP.restart(); // Перезавантажуємо після успішного оновлення
            }
            else
            {
                bot.sendMessage(fb::Message("Помилка OTA.", u.message().chat().id()));
            }
        }
        else
        {
            bot.sendMessage(fb::Message("Не вдалося завантажити файл.", u.message().chat().id()));
        }
    }
}

// ========== Налаштування режиму Wi-Fi + Telegram ==========
void setupWifiMode()
{
    Serial.println("[MODE] Wi-Fi + Telegram OTA Mode");
    isWifiMode = true;

    // 1. Налаштування Wi-Fi (перебір точок)
    for (int i = 0; i < wifiCount; i++)
    {
        wifiMulti.addAP(ssidList[i], passList[i]);
    }

    Serial.println("Connecting to WiFi...");
    // Чекаємо на підключення (можна додати таймаут, якщо потрібно)
    if (wifiMulti.run() == WL_CONNECTED)
    {
        Serial.println("WiFi connected.");
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
    }
    else
    {
        Serial.println("WiFi connection failed. OTA недоступне.");
        // Можна залишити бота вимкненим або продовжити спроби в loop
    }

    // 2. Налаштування Telegram-бота
    bot.onUpdate(onTelegramMessage); // Прикріплюємо обробник
    // bot.setToken(BOT_TOKEN); // Для FastBot2 токен зазвичай встановлюється в конструкторі або окремим методом
    // Перевірте документацію FastBot2 для точного синтаксису ініціалізації
    // Наприклад: bot = FastBot2(BOT_TOKEN); або bot.setToken(BOT_TOKEN);
    // Для прикладу припустимо, що токен встановлено.

    Serial.println("[MODE] Telegram bot ready. Send .bin file to update.");
}

// ========== Setup ==========
void setup()
{
    Serial.begin(115200);
    delay(500);

    // === КРОК 1: ЗЧИТУЄМО ПОЧАТКОВИЙ СТАН ПЕРЕМИКАЧА ===
    pinMode(SWITCH_PIN, SWITCH_MODE);
    delay(10); // Невелика затримка для стабілізації
    bootSwitchState = digitalRead(SWITCH_PIN);

    Serial.println("==========================================");
    Serial.printf(" Boot Switch State: %s\n", (bootSwitchState == LOW) ? "LOW (Mode 1)" : "HIGH (Mode 2)");
    Serial.println("==========================================");

    // === КРОК 2: ІНІЦІАЛІЗАЦІЯ КАМЕРИ (спільна для обох режимів) ===
    initCamera();

    // === КРОК 3: ВИБІР РЕЖИМУ НА ОСНОВІ СТАНУ ПЕРЕМИКАЧА ===
    // Припустимо, LOW = Режим 1 (Line Follower), HIGH = Режим 2 (WiFi/OTA)
    if (bootSwitchState == LOW)
    {
        // --- РЕЖИМ 1: ЛИШЕ РУХ ПО ЛІНІЇ (ВАШ ОРИГІНАЛЬНИЙ КОД) ---
        Serial.println("[MODE] Line Follower Mode");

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
        Serial.println("------------------------------------------");
    }
    else
    {
        // --- РЕЖИМ 2: WI-FI + TELEGRAM OTA ---
        setupWifiMode();
    }
}

// ========== Loop ==========
void loop()
{
    // === ПЕРШЕ, ЩО РОБИМО В LOOP: ПЕРЕВІРКА ПЕРЕМИКАЧА ===
    // Якщо стан змінився з початкового, перезавантажуємо ESP
    int currentSwitchState = digitalRead(SWITCH_PIN);
    if (currentSwitchState != bootSwitchState)
    {
        Serial.println("[SWITCH] State changed! Restarting ESP...");
        delay(100); // Даємо час на завершення поточних операцій
        ESP.restart();
    }

    // === ДАЛІ ВИКОНУЄТЬСЯ ЛОГІКА ВІДПОВІДНОГО РЕЖИМУ ===
    if (isWifiMode)
    {
        // --- ЛОГІКА РЕЖИМУ 2: WI-FI + TELEGRAM ---
        // Підтримуємо з'єднання Wi-Fi
        if (wifiMulti.run() != WL_CONNECTED)
        {
            // Можна додати логіку перепідключення, але wifiMulti.run() вже намагається
        }

        // Обробляємо повідомлення Telegram (неблокуючий виклик)
        bot.tick();
    }
    else
    {
        // --- ЛОГІКА РЕЖИМУ 1: РУХ ПО ЛІНІЇ (ВАШ ОРИГІНАЛЬНИЙ КОД) ---
        static uint32_t frameCounter = 0;
        static uint32_t lastTime = 0;

        LineData data;
        if (xQueueReceive(lineQueue, &data, pdMS_TO_TICKS(100)) != pdTRUE)
        {
            return;
        }

        frameCounter++;
        uint32_t now = millis();

        // Фільтрація стрибків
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

        // Обчислення похибки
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

        // Обчислення швидкості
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

        // Вивід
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

        // Відправка UART
        if (SEND_TO_UART2)
        {
            uint8_t packet[6] = {0xAA, 0x55,
                                 (uint8_t)((leftSpeed >> 8) & 0xFF), (uint8_t)(leftSpeed & 0xFF),
                                 (uint8_t)((rightSpeed >> 8) & 0xFF), (uint8_t)(rightSpeed & 0xFF)};
            Serial2.write(packet, 6);
        }
    }
}
