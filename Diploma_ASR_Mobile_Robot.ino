#include "esp_camera.h"

// ========== Піни камери AI Thinker ==========
// Ці макроси визначають, до яких GPIO підключені сигнали камери OV2640.
// PWDN — power down (живлення сенсора), -1 означає "не використовується".
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0  // Тактова частота камери
#define SIOD_GPIO_NUM 26 // I2C SDA для налаштування сенсора
#define SIOC_GPIO_NUM 27 // I2C SCL для налаштування сенсора

// ===== Шина даних 8 біт (Y2..Y9) =====
// Кожен пін передає один біт паралельного зображення.
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5

// ===== Синхросигнали =====
#define VSYNC_GPIO_NUM 25 // Вертикальна синхронізація (кінець кадру)
#define HREF_GPIO_NUM 23  // Горизонтальна синхронізація (рядок валідний)
#define PCLK_GPIO_NUM 22  // Такт пікселя

// ========== UART ==========
// Швидкість Serial та Serial2 (UART2) — 115200 бод.
#define SERIAL_BAUD 115200

// ========== Параметри розпізнавання ==========
// SCAN_ROW_RATIO — на якій висоті кадру сканувати (0.60 = 60% зверху).
// Це "точка попереду" робота, де лінія ще видима і не зникає за колесами.
#define SCAN_ROW_RATIO 0.60

// LINE_THRESHOLD — поріг "темного" пікселя. У GRAYSCALE 0=чорний, 255=білий.
// Все, що < 120, вважається лінією.
#define LINE_THRESHOLD 120

// Розміри кадру QVGA
#define IMAGE_WIDTH 320
#define IMAGE_HEIGHT 240

// Центр кадру по X — "ідеальна" позиція лінії.
#define CENTER_X (IMAGE_WIDTH / 2) // = 160

// ===== Надійність =====
// MIN_DARK_PIXELS — мінімальна кількість темних пікселів, щоб вважати лінію знайденою.
// MAX_GAP_PIXELS — максимальний розрив між темними пікселями (лінія має бути цілісною).
// DEAD_ZONE — "мертва зона" навколо центру: якщо похибка менша — їдемо прямо.
// MAX_JUMP_PER_FRAME — обмеження стрибка позиції лінії між кадрами (проти шуму).
#define MIN_DARK_PIXELS 30
#define MAX_GAP_PIXELS 30
#define DEAD_ZONE 40
#define MAX_JUMP_PER_FRAME 150

// ========== Керування ==========
// BASE_SPEED — базова швидкість (ШІМ 0..255).
// KP — коефіцієнт пропорційного регулятора (наскільки сильно повертати).
// MAX_STEER — максимальне відхилення швидкості одного колеса.
// LOST_SPEED_FACTOR — множник швидкості при втраті лінії.
#define BASE_SPEED 255
#define KP 3.0f
#define MAX_STEER 250
#define LOST_SPEED_FACTOR 1.0f

// ========== Прапорці ==========
// DEBUG_MODE — виводити діагностику в Serial.
// SEND_TO_UART2 — відправляти пакет керування моторами.
// PRINT_RAW_ROW — (зарезервовано, не використовується зараз).
#define DEBUG_MODE false
#define SEND_TO_UART2 true
#define PRINT_RAW_ROW false

// ========== Черга між ядрами ==========
// LineData — структура, яку Core 0 передає Core 1 через FreeRTOS-чергу.
typedef struct
{
    int linePos;    // X-координата центру лінії (0..319)
    int darkCount;  // Скільки темних пікселів у рядку
    bool lineFound; // Чи знайдено лінію (компактну групу)
} LineData;

QueueHandle_t lineQueue; // Черга (глибина 2)

// ========== Стан (доступний лише в Core 1) ==========
// prevLinePos — попередня позиція лінії для фільтрації стрибків.
// lastKnownDirection — останній напрямок руху (-1 ліво, +1 право, 0 прямо/невідомо).
static int prevLinePos = CENTER_X;
static int lastKnownDirection = 0;

// ========== Функція сканування рядка (виконується в Core 0) ==========
// isCompactGroup — перевіряє, чи темні пікселі утворюють компактну групу:
//   - кількість темних >= minPixels
//   - максимальний розрив між сусідніми темними <= maxGap
// Це відсіює шум та окремі темні плями.
bool isCompactGroup(uint8_t *row, int maxGap, int minPixels, int &outDarkCount)
{
    int count = 0;      // Лічильник темних пікселів
    int lastDark = -1;  // X-координата останнього темного пікселя
    int maxGapSeen = 0; // Максимальний розрив, який ми бачили

    for (int x = 0; x < IMAGE_WIDTH; x++)
    {
        if (row[x] < LINE_THRESHOLD) // Піксель темний?
        {
            count++;
            if (lastDark >= 0)
            {
                int gap = x - lastDark; // Відстань від попереднього темного
                if (gap > maxGapSeen)
                    maxGapSeen = gap;
            }
            lastDark = x;
        }
    }
    outDarkCount = count; // Повертаємо кількість через посилання
    if (count < minPixels)
        return false;              // Замало темного — лінії немає
    return (maxGapSeen <= maxGap); // Лінія цілісна?
}

// ========== Завдання Core 0: отримання кадру + вилучення даних рядка ==========
// cameraTask крутиться у нескінченному циклі на Core 0:
//   1) бере кадр з камери
//   2) бере потрібний рядок
//   3) рахує зважений центр темних пікселів
//   4) кладе результат у чергу (не блокуючись!)
void cameraTask(void *pvParameters)
{
    for (;;)
    {
        // Захоплення кадру (блокує, поки не готовий).
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb)
        {
            // Помилка захоплення — невелика пауза і повтор.
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Вибір рядка для сканування (60% висоти).
        int scanRow = (int)(IMAGE_HEIGHT * SCAN_ROW_RATIO);

        // Вказівник на початок цього рядка в буфері кадру.
        uint8_t *rowPtr = fb->buf + (scanRow * IMAGE_WIDTH);

        long weightedSum = 0;   // Сума (x * вага)
        long weightSum = 0;     // Сума ваг
        int darkPixelCount = 0; // Кількість темних пікселів

        // Проходимо по всьому рядку і обчислюємо зважений центр.
        // Вага = 255 - яскравість, тобто чим темніше, тим більша вага.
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

        // Перевірка компактності групи темних пікселів.
        int dummyDark = 0;
        bool lineFound = isCompactGroup(rowPtr, MAX_GAP_PIXELS, MIN_DARK_PIXELS, dummyDark);

        // Формуємо дані для передачі в Core 1.
        LineData data;
        data.lineFound = lineFound;
        data.darkCount = darkPixelCount;

        if (lineFound && weightSum > 0)
            // Центр мас темних пікселів (зважений).
            data.linePos = (int)lroundf((float)weightedSum / (float)weightSum);
        else
            // Лінії немає — повертаємо центр (нейтральне значення).
            data.linePos = CENTER_X;

        // Надсилаємо в чергу, не блокуючи (якщо черга повна, відкидаємо найстаріший кадр)
        if (xQueueSend(lineQueue, &data, 0) != pdTRUE)
        {
            // Черга повна: видаляємо найстаріший елемент і повторюємо спробу.
            // Так ми завжди маємо найсвіжіші дані (low-latency).
            LineData old;
            xQueueReceive(lineQueue, &old, 0);
            xQueueSend(lineQueue, &data, 0);
        }

        // Повертаємо буфер камери — обов'язково, інакше камера "застрягне".
        esp_camera_fb_return(fb);

        // Невелика затримка, щоб дозволити планувальнику працювати з іншими завданнями.
        vTaskDelay(1);
    }
}

void setup()
{
    Serial.begin(115200); // USB-UART для діагностики
    delay(500);           // Час на ініціалізацію Serial

    Serial.println("==========================================");
    Serial.println(" ESP32-CAM Line Follower - DUAL CORE");
    Serial.println("==========================================");

    // Ініціалізація камери
    // config — структура з усіма пінами та параметрами сенсора.
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0; // ШІМ-канал для XCLK
    config.ledc_timer = LEDC_TIMER_0;     // Таймер для XCLK

    // Піни шини даних
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    // Синхросигнали та I2C
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz = 20000000;            // 20 МГц — стандарт для OV2640
    config.pixel_format = PIXFORMAT_GRAYSCALE; // Ч/б — швидше і менше пам'яті
    config.frame_size = FRAMESIZE_QVGA;        // 320×240
    config.jpeg_quality = 12;                  // (не використовується для GRAYSCALE)
    config.fb_count = 2;                       // Два буфери — подвійна буферизація
    config.grab_mode = CAMERA_GRAB_LATEST;     // Беремо найсвіжіший кадр

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        Serial.printf("[ERROR] Camera init failed: 0x%x\n", err);
        return; // Без камери працювати немає сенсу
    }
    Serial.println("[OK] Camera initialized (GRAYSCALE QVGA)");

    // Перевертання кадру на 180° (бо камера фізично встановлена догори ногами).
    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL)
    {
        s->set_vflip(s, 1);
        s->set_hmirror(s, 1);
        Serial.println("[OK] Frame rotated 180°");
    }

    // UART2 — відправка команд на драйвер моторів.
    // TX = GPIO13, RX не використовується (-1).
    Serial2.begin(SERIAL_BAUD, SERIAL_8N1, -1, 13);
    Serial.println("[OK] UART2 ready on GPIO13 (TX)");

    // Створення черги (глибина 2 достатньо для конвеєра).
    // Глибина 2: один елемент обробляється, один чекає — мінімальна затримка.
    lineQueue = xQueueCreate(2, sizeof(LineData));
    if (lineQueue == NULL)
    {
        Serial.println("[ERROR] Queue creation failed!");
        return;
    }

    // Створення завдання камери в Core 0, пріоритет 2.
    // Стек 4096 байт — достатньо для esp_camera_fb_get.
    xTaskCreatePinnedToCore(
        cameraTask,   // Функція завдання
        "CameraTask", // Ім'я (для дебагу)
        4096,         // Розмір стеку
        NULL,         // Параметри
        2,            // Пріоритет
        NULL,         // Handle (не потрібен)
        0);           // Core 0
    Serial.println("[OK] Camera task pinned to Core 0");
    Serial.println("------------------------------------------");
}

void loop()
{
    // ========== Core 1: обробка даних рядка та відправка UART ==========
    static uint32_t frameCounter = 0; // Лічильник кадрів (для статистики)
    static uint32_t lastTime = 0;     // Час останнього виміру FPS

    LineData data;
    // Чекаємо дані з черги, максимум 100 мс.
    // Якщо Core 0 не встиг — просто пропускаємо ітерацію.
    if (xQueueReceive(lineQueue, &data, pdMS_TO_TICKS(100)) != pdTRUE)
    {
        // Немає даних, нічого не робимо.
        return;
    }

    frameCounter++;
    uint32_t now = millis();

    // ===== Фільтрація стрибків =====
    // Якщо лінія "стрибнула" більше ніж на MAX_JUMP_PER_FRAME пікселів —
    // обмежуємо стрибок (це майже завжди шум або перешкода).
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

    // ===== Обчислення похибки =====
    // error < 0 → лінія лівіше центру; error > 0 → правіше.
    int error = 0;
    int direction = 0;

    if (data.lineFound)
    {
        error = rawLinePos - CENTER_X;

        // Мертва зона: якщо похибка маленька — вважаємо, що їдемо прямо.
        if (abs(error) < DEAD_ZONE)
        {
            error = 0;
            direction = 0;
        }
        else if (error < 0)
            direction = -1; // Ліво
        else
            direction = 1;              // Право
        lastKnownDirection = direction; // Запам'ятовуємо для пошуку
    }
    else
    {
        // Лінія загублена — їдемо в останньому відомому напрямку.
        // error = максимальна похибка, щоб повернути максимально.
        direction = lastKnownDirection;
        error = lastKnownDirection * CENTER_X;
    }

    // ===== Обчислення швидкості =====
    // P-регулятор: steer пропорційний похибці.
    // Різниця швидкостей коліс = steer; сума залишається приблизно 2*BASE_SPEED.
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
        // Лінія загублена — шукаємо, крутячись на місці/повільно.
        int searchSpeed = (int)(BASE_SPEED * LOST_SPEED_FACTOR);
        if (lastKnownDirection > 0)
        {
            // Лінія була праворуч — крутимо праворуч (ліве колесо вперед, праве назад).
            // leftSpeed = 0;
            leftSpeed = -searchSpeed + 150;
            rightSpeed = searchSpeed;
        }
        else if (lastKnownDirection < 0)
        {
            // Лінія була ліворуч — крутимо ліворуч.
            leftSpeed = searchSpeed;
            rightSpeed = -searchSpeed + 150;
            // rightSpeed = 0;
        }
        else
        {
            // Напрямок невідомий — стоїмо.
            leftSpeed = 0;
            rightSpeed = 0;
        }
    }

    // ===== Вивід =====
    if (DEBUG_MODE)
    {
        // Формуємо рядок напрямку для зручності читання.
        const char *dirStr = data.lineFound ? (direction == -1 ? "LEFT   " : direction == 1 ? "RIGHT  "
                                                                                            : "STRAIGHT")
                                            : "LOST   ";
        Serial.printf("[%lu] LINE:%3d DIR:%s ERR:%+4d L:%+4d R:%+4d DARK:%3d\n",
                      frameCounter, data.lineFound ? rawLinePos : -1, dirStr,
                      data.lineFound ? error : 0, leftSpeed, rightSpeed, data.darkCount);

        // Кожні 20 кадрів рахуємо FPS (20000 = 20 кадрів * 1000 мс).
        if (frameCounter % 20 == 0)
        {
            float fps = (lastTime > 0) ? 20000.0f / (now - lastTime) : 0;
            lastTime = now;
            Serial.printf("  [STATS] FPS:%.1f\n", fps);
        }
    }

    // ===== Відправка UART =====
    // Пакет: [0xAA][0x55][L_hi][L_lo][R_hi][R_lo]
    // 0xAA 0x55 — "магічний заголовок" для синхронізації на приймачі.
    // Швидкості — 16-бітні signed (можуть бути від'ємними для реверсу).
    if (SEND_TO_UART2)
    {
        uint8_t packet[6] = {0xAA, 0x55,
                             (uint8_t)((leftSpeed >> 8) & 0xFF), (uint8_t)(leftSpeed & 0xFF),
                             (uint8_t)((rightSpeed >> 8) & 0xFF), (uint8_t)(rightSpeed & 0xFF)};
        Serial2.write(packet, 6);
    }
}
