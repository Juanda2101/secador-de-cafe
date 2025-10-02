#include <Arduino.h>
#include <Wire.h>
#include "RTClib.h"
#include <Adafruit_BME280.h>
#include <Adafruit_MAX31865.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// =============================================================================
// CONFIGURACIÓN DE PINES 
// =============================================================================

// Sensores
#define MAX31865_CS       5    
#define BME280_SDA       21    
#define BME280_SCL       22    

// Salidas a RELÉS (señales de control de 3.3V)
#define RELAY_PELTIER     25   ///< Control del relé para Peltier + ventilador entrada
#define RELAY_EXTRACTOR   26   ///< Control del relé para ventilador extracción
#define RELAY_MOTOR       27   ///< Control del relé para motor de rotación

// Alarmas
#define LED_ALARM_PIN    12    ///< LED indicador de alarma
#define BUZZER_PIN       14    ///< Buzzer sonoro

// =============================================================================
// PARÁMETROS DE CONTROL
// =============================================================================

#define TEMP_ACTIVATION       43.0f   ///< Umbral para activar calefacción (°C)
#define TEMP_DEACTIVATION     50.0f   ///< Umbral para desactivar calefacción (°C)
#define EXTRACTION_TEMP       55.0f   ///< Umbral para extracción de emergencia (°C)
#define ROTATION_INTERVAL     pdMS_TO_TICKS(300000)  ///< 5 minutos en ticks

// =============================================================================
// OBJETOS GLOBALES
// =============================================================================

Adafruit_BME280 bme;
Adafruit_MAX31865 pt100 = Adafruit_MAX31865(MAX31865_CS);
RTC_DS3231 rtc;

SemaphoreHandle_t xI2CMutex;
SemaphoreHandle_t xSPIMutex;

// Variables para promediado
float amb_temp_sum = 0, amb_hum_sum = 0, bean_temp_sum = 0;
int amb_temp_count = 0, amb_hum_count = 0, bean_temp_count = 0;

// Estado del sistema
bool peltier_active = false;
bool extraction_active = false;
TickType_t last_rotation_time = 0;

// =============================================================================
// TAREA: LECTURA DE SENSORES Y CONTROL
// =============================================================================

/**
 * @brief Tarea principal de lectura de sensores y control de relés
 * @param pv Parámetros (no usados)
 */
void vSensorControlTask(void *pv) {
    TickType_t last_amb_temp = xTaskGetTickCount();
    TickType_t last_amb_hum = xTaskGetTickCount();
    TickType_t last_bean_temp = xTaskGetTickCount();

    for (;;) {
        // Temperatura ambiente cada 2s
        if ((xTaskGetTickCount() - last_amb_temp) >= pdMS_TO_TICKS(2000)) {
            if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                float t = bme.readTemperature();
                if (!isnan(t)) {
                    amb_temp_sum += t;
                    amb_temp_count++;
                }
                xSemaphoreGive(xI2CMutex);
            }
            last_amb_temp = xTaskGetTickCount();
        }

        // Humedad ambiente cada ~1.43s
        if ((xTaskGetTickCount() - last_amb_hum) >= pdMS_TO_TICKS(1428)) {
            if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                float h = bme.readHumidity();
                if (!isnan(h)) {
                    amb_hum_sum += h;
                    amb_hum_count++;
                }
                xSemaphoreGive(xI2CMutex);
            }
            last_amb_hum = xTaskGetTickCount();
        }

        // Temperatura del grano cada 2s
        if ((xTaskGetTickCount() - last_bean_temp) >= pdMS_TO_TICKS(2000)) {
            if (xSemaphoreTake(xSPIMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                float t = pt100.temperature(100, 430.0);
                if (!isnan(t)) {
                    bean_temp_sum += t;
                    bean_temp_count++;

                    // CONTROL PELTIER (a través del relé)
                    if (!peltier_active && t <= TEMP_ACTIVATION) {
                        digitalWrite(RELAY_PELTIER, HIGH);  // Activa relé → enciende Peltier
                        peltier_active = true;
                    }
                    else if (peltier_active && t >= TEMP_DEACTIVATION) {
                        digitalWrite(RELAY_PELTIER, LOW);   // Desactiva relé → apaga Peltier
                        peltier_active = false;
                    }

                    // EXTRACCIÓN DE EMERGENCIA
                    if (t >= EXTRACTION_TEMP && !extraction_active) {
                        digitalWrite(RELAY_EXTRACTOR, HIGH); // Activa ventilador extracción
                        digitalWrite(RELAY_PELTIER, LOW);    // Apaga Peltier
                        peltier_active = false;
                        extraction_active = true;
                        triggerAlarm();
                    }
                    else if (t < (EXTRACTION_TEMP - 2.0f) && extraction_active) {
                        digitalWrite(RELAY_EXTRACTOR, LOW);
                        extraction_active = false;
                    }
                }
                xSemaphoreGive(xSPIMutex);
            }
            last_bean_temp = xTaskGetTickCount();
        }

        // ROTACIÓN CADA 5 MINUTOS
        if ((xTaskGetTickCount() - last_rotation_time) >= ROTATION_INTERVAL) {
            rotateBeans();
            last_rotation_time = xTaskGetTickCount();
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// =============================================================================
// TAREA: IMPRESIÓN SERIAL
// =============================================================================

/**
 * @brief Imprime datos promediados cada 10 segundos
 * @param pv Parámetros (no usados)
 */
void vPrintTask(void *pv) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));

        float avg_temp = 0, avg_hum = 0, avg_bean = 0;
        xSemaphoreTake(xI2CMutex, portMAX_DELAY);
        if (amb_temp_count > 0) {
            avg_temp = amb_temp_sum / amb_temp_count;
            amb_temp_sum = 0; amb_temp_count = 0;
        }
        if (amb_hum_count > 0) {
            avg_hum = amb_hum_sum / amb_hum_count;
            amb_hum_sum = 0; amb_hum_count = 0;
        }
        xSemaphoreGive(xI2CMutex);

        xSemaphoreTake(xSPIMutex, portMAX_DELAY);
        if (bean_temp_count > 0) {
            avg_bean = bean_temp_sum / bean_temp_count;
            bean_temp_sum = 0; bean_temp_count = 0;
        }
        xSemaphoreGive(xSPIMutex);

        DateTime now;
        if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            now = rtc.now();
            xSemaphoreGive(xI2CMutex);
        }

        char buffer[120];
        snprintf(buffer, sizeof(buffer),
            "%04d-%02d-%02d %02d:%02d:%02d,%.2f,%.2f,%.2f,%s",
            now.year(), now.month(), now.day(),
            now.hour(), now.minute(), now.second(),
            avg_temp, avg_hum, avg_bean,
            peltier_active ? "ON" : "OFF"
        );
        Serial.println(buffer);
    }
}

// =============================================================================
// FUNCIONES AUXILIARES
// =============================================================================

/**
 * @brief Activa el motor de rotación mediante relé durante 8 segundos
 */
void rotateBeans() {
    float current_temp = NAN;
    if (xSemaphoreTake(xSPIMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        current_temp = pt100.temperature(100, 430.0);
        xSemaphoreGive(xSPIMutex);
    }

    if (!isnan(current_temp) && current_temp <= 60.0f) {
        digitalWrite(RELAY_MOTOR, HIGH);   // Activa relé del motor
        vTaskDelay(pdMS_TO_TICKS(8000));
        digitalWrite(RELAY_MOTOR, LOW);    // Desactiva relé del motor
    }
}

/**
 * @brief Activa alarma visual y sonora
 */
void triggerAlarm() {
    for (int i = 0; i < 3; i++) {
        digitalWrite(LED_ALARM_PIN, HIGH);
        tone(BUZZER_PIN, 1000, 300);
        vTaskDelay(pdMS_TO_TICKS(400));
        digitalWrite(LED_ALARM_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(400));
    }
}

// =============================================================================
// INICIALIZACIÓN
// =============================================================================

/**
 * @brief Configuración inicial del sistema
 */
void setup() {
    Serial.begin(115200);
    Wire.begin(BME280_SDA, BME280_SCL);

    // Inicializar sensores...
    if (!rtc.begin() || !bme.begin(0x76)) {
        while (1) { digitalWrite(LED_ALARM_PIN, !digitalRead(LED_ALARM_PIN)); delay(500); }
    }
    if (rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    pt100.begin(MAX31865_3WIRE);
    pt100.clearFault();

    // Configurar pines de RELÉS y alarmas como salidas
    pinMode(RELAY_PELTIER, OUTPUT);
    pinMode(RELAY_EXTRACTOR, OUTPUT);
    pinMode(RELAY_MOTOR, OUTPUT);
    pinMode(LED_ALARM_PIN, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);

    // Estado inicial: todos los relés APAGADOS (seguro)
    digitalWrite(RELAY_PELTIER, LOW);
    digitalWrite(RELAY_EXTRACTOR, LOW);
    digitalWrite(RELAY_MOTOR, LOW);
    digitalWrite(LED_ALARM_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);

    // Recursos FreeRTOS
    xI2CMutex = xSemaphoreCreateMutex();
    xSPIMutex = xSemaphoreCreateMutex();

    // Tareas
    xTaskCreate(vSensorControlTask, "SensorCtrl", 3072, NULL, 2, NULL);
    xTaskCreate(vPrintTask, "Printer", 2048, NULL, 1, NULL);

    Serial.println("Sistema iniciado. Salida cada 10s: timestamp,temp_amb,hum_amb,temp_grano,estado_peltier");
    Serial.println("NOTA: Los actuadores se controlan mediante RELÉS externos.");
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}