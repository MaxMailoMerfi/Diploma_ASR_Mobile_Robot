#include "esp_camera.h" // Підключаємо бібліотеку для роботи з камерою ESP32-CAM (драйвер esp32-camera)

// ========== Піни камери AI Thinker ==========  // Секція визначення GPIO-пінів для плати AI Thinker ESP32-CAM
#define PWDN_GPIO_NUM 32  // Пін Power Down камери (керує живленням сенсора; -1 якщо не використовується)
#define RESET_GPIO_NUM -1 // Пін Reset камери; -1 означає, що пін не підключений/не використовується
#define XCLK_GPIO_NUM 0   // Пін XCLK — тактовий сигнал для камери (генерується ESP32)
#define SIOD_GPIO_NUM 26  // Пін SDA шини SCCB (I2C-подібна) для конфігурації сенсора
#define SIOC_GPIO_NUM 27  // Пін SCL шини SCCB для конфігурації сенсора
#define Y9_GPIO_NUM 35    // Біт 9 паралельної шини даних камери (D7)
#define Y8_GPIO_NUM 34    // Біт 8 паралельної шини даних камери (D6)
#define Y7_GPIO_NUM 39    // Біт 7 паралельної шини даних камери (D5)
#define Y6_GPIO_NUM 36    // Біт 6 паралельної шини даних камери (D4)
#define Y5_GPIO_NUM 21    // Біт 5 паралельної шини даних камери (D3)
#define Y4_GPIO_NUM 19    // Біт 4 паралельної шини даних камери (D2)
#define Y3_GPIO_NUM 18    // Біт 3 паралельної шини даних камери (D1)
#define Y2_GPIO_NUM 5     // Біт 2 паралельної шини даних камери (D0)
#define VSYNC_GPIO_NUM 25 // Пін вертикальної синхронізації (початок/кінець кадру)
#define HREF_GPIO_NUM 23  // Пін горизонтальної синхронізації (початок/кінець рядка)
#define PCLK_GPIO_NUM 22  // Пін тактового сигналу пікселів (стробує кожен байт даних)

// ========== UART ==========  // Секція налаштувань послідовного порту
#define SERIAL_BAUD 115200 // Швидкість UART2 для зв'язку з іншим мікроконтролером (наприклад, Arduino/STM32)

// ========== Параметри розпізнавання ==========  // Секція параметрів алгоритму пошуку лінії
#define SCAN_ROW_RATIO 0.30        // Який рядок кадру сканувати: 40% висоти зверху (0.40 * 240 = 96)
#define LINE_THRESHOLD 120         // Поріг яскравості: пікселі зі значенням < 120 вважаються "темними" (лінія)
#define IMAGE_WIDTH 320            // Ширина зображення QVGA у пікселях
#define IMAGE_HEIGHT 240           // Висота зображення QVGA у пікселях
#define CENTER_X (IMAGE_WIDTH / 2) // Центр зображення по X = 160 (цільова позиція лінії)

// ===== Надійність =====  // Секція параметрів, що підвищують стабільність детекції
#define MIN_DARK_PIXELS 10    // Мінімальна кількість темних пікселів у рядку, щоб вважати це лінією
#define MAX_GAP_PIXELS 12     // Максимальний розрив між темними пікселями (більший розрив => це не одна лінія)
#define DEAD_ZONE 20          // Мертва зона: якщо похибка < 20 пікселів, вважаємо, що їдемо прямо
#define MAX_JUMP_PER_FRAME 20 // Максимальний стрибок позиції лінії за один кадр (захист від викидів)

// ========== Керування ==========  // Секція параметрів PID-подібного керування моторами
#define BASE_SPEED 255         // Базова швидкість моторів (0..255)
#define KP 1.5f                // Пропорційний коефіцієнт: steer = error * KP
#define MAX_STEER 250          // Максимальне відхилення керма (обмеження різниці швидкостей)
#define LOST_SPEED_FACTOR 1.0f // Коефіцієнт швидкості пошуку, коли лінію втрачено

// ========== Прапорці ==========  // Секція перемикачів режимів
#define DEBUG_MODE true     // Увімкнути/вимкнути вивід діагностики в Serial
#define SEND_TO_UART2 true  // Увімкнути/вимкнути відправку пакетів керування в UART2
#define PRINT_RAW_ROW false // (Не використовується в коді) Прапорець для друку сирого рядка

// ========== Черга між ядрами ==========  // Секція структури для передачі даних між Core 0 і Core 1
typedef struct // Оголошуємо тип структури
{
    int linePos;    // Позиція лінії по X (центр темної групи)
    int darkCount;  // Кількість темних пікселів у рядку
    bool lineFound; // Чи знайдено лінію (true/false)
} LineData;         // Ім'я типу — LineData

QueueHandle_t lineQueue; // Хендл черги FreeRTOS для передачі LineData між ядрами

// ========== Стан (доступний лише в Core 1) ==========  // Змінні, що використовуються тільки в loop() (Core 1)
static int prevLinePos = CENTER_X; // Попередня позиція лінії (для фільтрації стрибків), стартує з центру
static int lastKnownDirection = 0; // Останній відомий напрямок руху лінії (-1 ліво, +1 право, 0 прямо)

// ========== Функція сканування рядка (виконується в Core 0) ==========  // Перевіряє, чи темні пікселі утворюють компактну групу
bool isCompactGroup(uint8_t *row, int maxGap, int minPixels, int &outDarkCount) // Вхід: вказівник на рядок, макс. розрив, мін. кількість; вихід: к-сть темних
{
    int count = 0;      // Лічильник темних пікселів
    int lastDark = -1;  // Індекс останнього темного пікселя (-1 = ще не було)
    int maxGapSeen = 0; // Максимальний побачений розрив між темними пікселями

    for (int x = 0; x < IMAGE_WIDTH; x++) // Проходимо по всіх пікселях рядка зліва направо
    {
        if (row[x] < LINE_THRESHOLD) // Якщо піксель темніший за поріг — це "лінія"
        {
            count++;           // Збільшуємо лічильник темних пікселів
            if (lastDark >= 0) // Якщо вже був попередній темний піксель
            {
                int gap = x - lastDark; // Обчислюємо відстань (розрив) між ними
                if (gap > maxGapSeen)   // Якщо цей розрив більший за попередній максимум
                    maxGapSeen = gap;   // Оновлюємо максимум
            }
            lastDark = x; // Запам'ятовуємо поточний темний піксель як останній
        }
    }
    outDarkCount = count;          // Повертаємо кількість темних пікселів через параметр
    if (count < minPixels)         // Якщо темних пікселів замало — це не лінія
        return false;              // Повертаємо false
    return (maxGapSeen <= maxGap); // Лінія вважається цілісною, якщо максимальний розрив <= дозволеного
}

// ========== Завдання Core 0: отримання кадру + вилучення даних рядка ==========  // Основне завдання камери
void cameraTask(void *pvParameters) // Функція завдання FreeRTOS (параметр не використовується)
{
    for (;;) // Нескінченний цикл завдання
    {
        camera_fb_t *fb = esp_camera_fb_get(); // Отримуємо вказівник на буфер кадру (frame buffer)
        if (!fb)                               // Якщо кадр не отримано
        {
            vTaskDelay(pdMS_TO_TICKS(10)); // Чекаємо 10 мс і пробуємо знову
            continue;                      // Переходимо на наступну ітерацію
        }

        int scanRow = (int)(IMAGE_HEIGHT * SCAN_ROW_RATIO);  // Обчислюємо індекс рядка для сканування (96)
        uint8_t *rowPtr = fb->buf + (scanRow * IMAGE_WIDTH); // Вказівник на початок цього рядка в буфері

        long weightedSum = 0;   // Сума (x * вага) для зваженого центру
        long weightSum = 0;     // Сума ваг (255 - яскравість) для нормалізації
        int darkPixelCount = 0; // Кількість темних пікселів у рядку

        for (int x = 0; x < IMAGE_WIDTH; x++) // Проходимо по всіх пікселях вибраного рядка
        {
            uint8_t pixel = rowPtr[x];  // Беремо значення яскравості пікселя (0..255)
            if (pixel < LINE_THRESHOLD) // Якщо піксель темніший за поріг
            {
                int w = 255 - pixel;        // Вага: чим темніший піксель, тим більша вага
                weightedSum += (long)x * w; // Додаємо x, помножене на вагу
                weightSum += w;             // Додаємо вагу до загальної суми
                darkPixelCount++;           // Збільшуємо лічильник темних пікселів
            }
        }

        int dummyDark = 0;                                                                   // Тимчасова змінна (тут не використовується)
        bool lineFound = isCompactGroup(rowPtr, MAX_GAP_PIXELS, MIN_DARK_PIXELS, dummyDark); // Перевіряємо компактність групи

        LineData data;                   // Створюємо структуру для передачі
        data.lineFound = lineFound;      // Записуємо, чи знайдено лінію
        data.darkCount = darkPixelCount; // Записуємо кількість темних пікселів

        if (lineFound && weightSum > 0)                                         // Якщо лінія знайдена і є вага
            data.linePos = (int)lroundf((float)weightedSum / (float)weightSum); // Зважений центр лінії, округлений
        else                                                                    // Інакше
            data.linePos = CENTER_X;                                            // Вважаємо позицію центром (нейтрально)

        // Надсилаємо в чергу, не блокуємо (якщо черга повна, відкидаємо найстаріший кадр)  // Коментар з оригіналу
        if (xQueueSend(lineQueue, &data, 0) != pdTRUE) // Пробуємо покласти дані в чергу без очікування
        {
            // Черга повна: видаляємо найстаріший елемент і повторюємо спробу  // Коментар з оригіналу
            LineData old;                      // Тимчасова змінна для старого елемента
            xQueueReceive(lineQueue, &old, 0); // Видаляємо найстаріший елемент з черги
            xQueueSend(lineQueue, &data, 0);   // Кладемо новий елемент
        }

        esp_camera_fb_return(fb); // Повертаємо буфер кадру драйверу (звільняємо пам'ять)
        // Невелика затримка, щоб дозволити планувальнику працювати з іншими завданнями  // Коментар з оригіналу
        vTaskDelay(1); // Поступаємось CPU на 1 тік (дозволяє іншим завданням працювати)
    }
}

void setup() // Функція ініціалізації (виконується один раз при старті)
{
    Serial.begin(115200); // Ініціалізуємо Serial (USB) на 115200 бод
    delay(500);           // Чекаємо 500 мс для стабілізації

    Serial.println("=========================================="); // Друк розділювача
    Serial.println(" ESP32-CAM Line Follower - DUAL CORE");       // Друк заголовка
    Serial.println("=========================================="); // Друк розділювача

    // Ініціалізація камери  // Коментар з оригіналу
    camera_config_t config;                    // Створюємо структуру конфігурації камери
    config.ledc_channel = LEDC_CHANNEL_0;      // LEDC-канал для генерації XCLK
    config.ledc_timer = LEDC_TIMER_0;          // LEDC-таймер для XCLK
    config.pin_d0 = Y2_GPIO_NUM;               // Прив'язуємо біт D0 до GPIO з макросу
    config.pin_d1 = Y3_GPIO_NUM;               // Прив'язуємо біт D1
    config.pin_d2 = Y4_GPIO_NUM;               // Прив'язуємо біт D2
    config.pin_d3 = Y5_GPIO_NUM;               // Прив'язуємо біт D3
    config.pin_d4 = Y6_GPIO_NUM;               // Прив'язуємо біт D4
    config.pin_d5 = Y7_GPIO_NUM;               // Прив'язуємо біт D5
    config.pin_d6 = Y8_GPIO_NUM;               // Прив'язуємо біт D6
    config.pin_d7 = Y9_GPIO_NUM;               // Прив'язуємо біт D7
    config.pin_xclk = XCLK_GPIO_NUM;           // Пін тактування камери
    config.pin_pclk = PCLK_GPIO_NUM;           // Пін стробування пікселів
    config.pin_vsync = VSYNC_GPIO_NUM;         // Пін вертикальної синхронізації
    config.pin_href = HREF_GPIO_NUM;           // Пін горизонтальної синхронізації
    config.pin_sccb_sda = SIOD_GPIO_NUM;       // SDA шини конфігурації
    config.pin_sccb_scl = SIOC_GPIO_NUM;       // SCL шини конфігурації
    config.pin_pwdn = PWDN_GPIO_NUM;           // Пін Power Down
    config.pin_reset = RESET_GPIO_NUM;         // Пін Reset (-1 = не використовується)
    config.xclk_freq_hz = 20000000;            // Частота XCLK = 20 МГц (стандарт для OV2640)
    config.pixel_format = PIXFORMAT_GRAYSCALE; // Формат пікселів — градації сірого (швидше і менше пам'яті)
    config.frame_size = FRAMESIZE_QVGA;        // Розмір кадру QVGA = 320x240
    config.jpeg_quality = 12;                  // Якість JPEG (не використовується для GRAYSCALE, але потрібне поле)
    config.fb_count = 2;                       // Кількість буферів кадрів (2 = подвійна буферизація)
    config.grab_mode = CAMERA_GRAB_LATEST;     // Завжди брати найсвіжіший кадр (не чергу)

    esp_err_t err = esp_camera_init(&config); // Ініціалізуємо камеру з конфігурацією
    if (err != ESP_OK)                        // Якщо ініціалізація невдала
    {
        Serial.printf("[ERROR] Camera init failed: 0x%x\n", err); // Друкуємо код помилки
        return;                                                   // Виходимо з setup (камера не працює)
    }
    Serial.println("[OK] Camera initialized (GRAYSCALE QVGA)"); // Повідомляємо про успіх

    // Перевертання  // Коментар з оригіналу
    sensor_t *s = esp_camera_sensor_get(); // Отримуємо вказівник на структуру сенсора
    if (s != NULL)                         // Якщо сенсор доступний
    {
        s->set_vflip(s, 1);                        // Вертикальне віддзеркалення (перевертання)
        s->set_hmirror(s, 1);                      // Горизонтальне віддзеркалення
        Serial.println("[OK] Frame rotated 180°"); // Повідомляємо про поворот на 180°
    }

    // UART2  // Коментар з оригіналу
    Serial2.begin(SERIAL_BAUD, SERIAL_8N1, -1, 13);    // Ініціалізуємо UART2: 115200, 8N1, RX=-1 (не використовується), TX=GPIO13
    Serial.println("[OK] UART2 ready on GPIO13 (TX)"); // Повідомляємо про готовність UART2

    // Створення черги (глибина 2 достатньо для конвеєра)  // Коментар з оригіналу
    lineQueue = xQueueCreate(2, sizeof(LineData)); // Створюємо чергу на 2 елементи типу LineData
    if (lineQueue == NULL)                         // Якщо черга не створена (нестача пам'яті)
    {
        Serial.println("[ERROR] Queue creation failed!"); // Повідомляємо про помилку
        return;                                           // Виходимо
    }

    // Створення завдання камери в Core 0, пріоритет 2  // Коментар з оригіналу
    xTaskCreatePinnedToCore(
        cameraTask,                                               // Функція завдання
        "CameraTask",                                             // Ім'я завдання (для відладки)
        4096,                                                     // Розмір стеку завдання (байти)
        NULL,                                                     // Параметр, що передається у завдання
        2,                                                        // Пріоритет (2 — вище за idle, нижче за критичні)
        NULL,                                                     // Хендл завдання (не потрібен)
        0);                                                       // Прив'язка до Core 0 (ядро, де працює WiFi, але тут лише камера)
    Serial.println("[OK] Camera task pinned to Core 0");          // Повідомляємо про створення завдання
    Serial.println("------------------------------------------"); // Друк розділювача
}

void loop() // Головний цикл (виконується в Core 1)
{
    // ========== Core 1: обробка даних рядка та відправка UART ==========  // Коментар з оригіналу
    static uint32_t frameCounter = 0; // Лічильник кадрів (статичний — зберігається між викликами)
    static uint32_t lastTime = 0;     // Час попереднього вимірювання FPS

    LineData data; // Змінна для прийому даних з черги
    // Чекаємо дані з черги, максимум 100 мс  // Коментар з оригіналу
    if (xQueueReceive(lineQueue, &data, pdMS_TO_TICKS(100)) != pdTRUE) // Чекаємо до 100 мс на нові дані
    {
        // Немає даних, нічого не робимо  // Коментар з оригіналу
        return; // Виходимо з loop, поки немає даних
    }

    frameCounter++;          // Збільшуємо лічильник кадрів
    uint32_t now = millis(); // Поточний час у мс

    // Фільтрація стрибків  // Коментар з оригіналу
    int rawLinePos = data.linePos; // Беремо сиру позицію лінії
    if (data.lineFound)            // Якщо лінію знайдено
    {
        int delta = rawLinePos - prevLinePos; // Обчислюємо різницю з попередньою позицією
        if (delta > MAX_JUMP_PER_FRAME)       // Якщо стрибок завеликий вправо
            delta = MAX_JUMP_PER_FRAME;       // Обмежуємо його
        if (delta < -MAX_JUMP_PER_FRAME)      // Якщо стрибок завеликий вліво
            delta = -MAX_JUMP_PER_FRAME;      // Обмежуємо його
        rawLinePos = prevLinePos + delta;     // Нова позиція = попередня + обмежений стрибок
        prevLinePos = rawLinePos;             // Оновлюємо попередню позицію
    }

    // Обчислення похибки  // Коментар з оригіналу
    int error = 0;     // Похибка (наскільки лінія зміщена від центру)
    int direction = 0; // Напрямок (-1 ліво, +1 право, 0 прямо)

    if (data.lineFound) // Якщо лінію знайдено
    {
        error = rawLinePos - CENTER_X; // Похибка = позиція лінії мінус центр
        if (abs(error) < DEAD_ZONE)    // Якщо похибка в межах мертвої зони
        {
            error = 0;     // Обнуляємо похибку
            direction = 0; // Рухаємось прямо
        }
        else if (error < 0)             // Якщо лінія лівіше центру
            direction = -1;             // Напрямок ліво
        else                            // Інакше (лінія правіше)
            direction = 1;              // Напрямок право
        lastKnownDirection = direction; // Запам'ятовуємо останній напрямок
    }
    else // Якщо лінію не знайдено
    {
        direction = lastKnownDirection;        // Використовуємо останній відомий напрямок
        error = lastKnownDirection * CENTER_X; // Штучна максимальна похибка для пошуку
    }

    // ========== Обчислення швидкості (ВАРІАНТ 1) ==========
    int steer = 0;             // Кермо (величина підрулювання)
    int leftSpeed, rightSpeed; // Швидкості лівого і правого моторів

    if (data.lineFound) // Якщо лінія є
    {
        steer = (int)lroundf(error * KP);                // Пропорційне керування: steer = error * KP
        steer = constrain(steer, -MAX_STEER, MAX_STEER); // Обмежуємо steer діапазоном [-MAX_STEER, +MAX_STEER]

        // Диференціальне керування: ОДИН мотор завжди на максимумі 255,
        // інший гальмує рівно на стільки, скільки потрібно для повороту.
        // НЕ гальмуємо обома моторами!
        if (steer > 0)
        {
            // Поворот праворуч: правий тягне на максимум, лівий гальмує
            rightSpeed = BASE_SPEED;
            // leftSpeed = BASE_SPEED - steer;
            leftSpeed = 0; // Лівий мотор гальмує на максимум (0) для різкого повороту
        }
        else if (steer < 0)
        {
            // Поворот ліворуч: лівий тягне на максимум, правий гальмує
            leftSpeed = BASE_SPEED;
            // rightSpeed = BASE_SPEED + steer; // steer < 0, тому додаємо від'ємне значення
            rightSpeed = 0; // Правий мотор гальмує на максимум (0) для різкого повороту
        }
        else
        {
            // Прямо: обидва мотори на максимумі
            leftSpeed = BASE_SPEED;
            rightSpeed = BASE_SPEED;
        }

        leftSpeed = constrain(leftSpeed, -255, 255);   // Обмежуємо швидкість [-255, 255]
        rightSpeed = constrain(rightSpeed, -255, 255); // Обмежуємо швидкість [-255, 255]
    }
    else // Якщо лінію втрачено
    {
        int searchSpeed = (int)(BASE_SPEED * LOST_SPEED_FACTOR); // Швидкість пошуку
        if (lastKnownDirection > 0)                              // Якщо лінія була праворуч
        {
            leftSpeed = -searchSpeed; // Лівий мотор назад
            rightSpeed = searchSpeed; // Правий крутиться — поворот праворуч
        }
        else if (lastKnownDirection < 0) // Якщо лінія була ліворуч
        {
            leftSpeed = searchSpeed;  // Лівий крутиться
            rightSpeed = -searchSpeed; // Правий назад — поворот ліворуч
        }
        else // Якщо напрямок невідомий
        {
            leftSpeed = 0; // Обидва мотори стоять
            rightSpeed = 0;
        }
    }

    // Вивід  // Коментар з оригіналу
    if (DEBUG_MODE) // Якщо увімкнено режим відладки
    {
        const char *dirStr = data.lineFound ? (direction == -1 ? "LEFT   " : direction == 1 ? "RIGHT  "
                                                                                            : "STRAIGHT")
                                            : "LOST   "; // Рядок напрямку для друку
        Serial.printf("[%lu] LINE:%3d DIR:%s ERR:%+4d L:%+4d R:%+4d DARK:%3d\n",
                      frameCounter, data.lineFound ? rawLinePos : -1, dirStr,
                      data.lineFound ? error : 0, leftSpeed, rightSpeed, data.darkCount); // Друкуємо діагностику

        if (frameCounter % 20 == 0) // Кожні 20 кадрів
        {
            float fps = (lastTime > 0) ? 20000.0f / (now - lastTime) : 0; // Обчислюємо FPS (20 кадрів / час)
            lastTime = now;                                               // Запам'ятовуємо час
            Serial.printf("  [STATS] FPS:%.1f\n", fps);                   // Друкуємо FPS
        }
    }

    // Відправка UART  // Коментар з оригіналу
    if (SEND_TO_UART2) // Якщо увімкнено відправку в UART2
    {
        uint8_t packet[6] = {0xAA, 0x55,
                             (uint8_t)((leftSpeed >> 8) & 0xFF), (uint8_t)(leftSpeed & 0xFF),
                             (uint8_t)((rightSpeed >> 8) & 0xFF), (uint8_t)(rightSpeed & 0xFF)}; // Формуємо пакет: заголовок + 2 байти ліво + 2 байти право (big-endian, signed)
        Serial2.write(packet, 6);                                                                // Відправляємо 6 байтів у UART2
    }
}