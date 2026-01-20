#include <stdio.h>                     // printf
#include <math.h>                      // Operaciones matemáticas
#include "freertos/FreeRTOS.h"         // Núcleo FreeRTOS
#include "freertos/task.h"             // Tareas y delays
#include "driver/i2c.h"                // Driver I2C ESP32
#include "esp_system.h"                // Sistema ESP32
#include "esp_err.h"                   // Manejo de errores

// PLACA Y MÓDULOS
// ESP32-WROOM-32 2AC7Z ← MPU9265: 3V3, GND, G21 (SDA), G22 (SCL)

// ==============================
// DEFINICIONES I2C
// ==============================

#define I2C_PORT I2C_NUM_0              // Puerto I2C
#define I2C_SDA GPIO_NUM_21             // SDA
#define I2C_SCL GPIO_NUM_22             // SCL
#define I2C_FREQ 400000                 // 400 kHz

// ==============================
// DIRECCIONES I2C
// ==============================

#define MPU9250_ADDR 0x68               // Dirección MPU9250
#define AK8963_ADDR  0x0C               // Dirección magnetómetro

// ==============================
// REGISTROS MPU9250
// ==============================

#define PWR_MGMT_1     0x6B
#define INT_PIN_CFG   0x37
#define ACCEL_XOUT_H  0x3B
#define GYRO_XOUT_H   0x43

// ==============================
// REGISTROS AK8963
// ==============================

#define AK8963_ST1    0x02
#define AK8963_HXL    0x03
#define AK8963_ST2    0x09
#define AK8963_CNTL1  0x0A

// ==============================
// CONSTANTES DE ESCALA (USADAS)
// ==============================

static const float aRes = 2.0f / 32768.0f;     // g/LSB
static const float gRes = 250.0f / 32768.0f;   // deg/s/LSB
static const float mRes = 4912.0f / 32760.0f;  // uT/LSB

//static const float Kp = 2.0f;                  // Ganancia Mahony

// ==============================
// VARIABLES GLOBALES
// ==============================

float roll_deg = 0.0f;                         // Roll
float pitch_deg = 0.0f;                        // Pitch
float yaw_deg = 0.0f;                          // Yaw

// ==============================
// FUNCIONES BÁSICAS I2C
// ==============================

// Escribir un byte por I2C
void i2c_escribir_byte(uint8_t addr, uint8_t reg, uint8_t data)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();        // Crear comando I2C
    i2c_master_start(cmd);                               // Start
    i2c_master_write_byte(cmd, addr << 1 | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);                                // Stop
    i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);                            // Liberar comando
}

// Leer múltiples bytes por I2C
void i2c_leer_bytes(uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, addr << 1 | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, addr << 1 | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, len, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
}

// ==============================
// LECTURA DE SENSORES
// ==============================

// Leer acelerómetro y giroscopio
void leer_mpu9250(float *ax, float *ay, float *az, float *gx, float *gy, float *gz)
{
    uint8_t buffer[14];                                      // Buffer datos
    i2c_leer_bytes(MPU9250_ADDR, ACCEL_XOUT_H, buffer, 14); // Leer sensores

    int16_t ax_raw = (buffer[0] << 8) | buffer[1];
    int16_t ay_raw = (buffer[2] << 8) | buffer[3];
    int16_t az_raw = (buffer[4] << 8) | buffer[5];

    int16_t gx_raw = (buffer[8] << 8) | buffer[9];
    int16_t gy_raw = (buffer[10] << 8) | buffer[11];
    int16_t gz_raw = (buffer[12] << 8) | buffer[13];

    *ax = ax_raw * aRes;                                     // Usar aRes
    *ay = ay_raw * aRes;
    *az = az_raw * aRes;

    *gx = gx_raw * gRes;                                     // Usar gRes
    *gy = gy_raw * gRes;
    *gz = gz_raw * gRes;
}

// Leer magnetómetro AK8963 (CORREGIDO)
int leer_ak8963(float *mx, float *my, float *mz)
{
    uint8_t st1;
    i2c_leer_bytes(AK8963_ADDR, AK8963_ST1, &st1, 1);        // Leer ST1

    if (!(st1 & 0x01)) return 0;                             // Data no lista

    uint8_t buffer[6];
    i2c_leer_bytes(AK8963_ADDR, AK8963_HXL, buffer, 6);      // Leer 6 bytes

    uint8_t st2;
    i2c_leer_bytes(AK8963_ADDR, AK8963_ST2, &st2, 1);        // Leer ST2

    if (st2 & 0x08) return 0;                                // Overflow

    int16_t mx_raw = (buffer[1] << 8) | buffer[0];
    int16_t my_raw = (buffer[3] << 8) | buffer[2];
    int16_t mz_raw = (buffer[5] << 8) | buffer[4];

    *mx = mx_raw * mRes;                                     // Usar mRes
    *my = my_raw * mRes;
    *mz = mz_raw * mRes;

    return 1;
}

// ==============================
// PUNTO DE PARTIDA
// ==============================

void app_main()
{
    // CONFIGURACIÓN I2C
    i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ
    };

    i2c_param_config(I2C_PORT, &config);                     // Aplicar config
    i2c_driver_install(I2C_PORT, config.mode, 0, 0, 0);     // Instalar driver

    // DESPERTAR MPU9250
    i2c_escribir_byte(MPU9250_ADDR, PWR_MGMT_1, 0x00);

    // HABILITAR BYPASS I2C
    i2c_escribir_byte(MPU9250_ADDR, INT_PIN_CFG, 0x02);

    // CONFIGURAR AK8963 MODO CONTINUO 100Hz
    i2c_escribir_byte(AK8963_ADDR, AK8963_CNTL1, 0x16);

    // VARIABLES DE LECTURA
    float ax, ay, az, gx, gy, gz, mx, my, mz;

    // BUCLE PRINCIPAL
    while (1)
    {
        leer_mpu9250(&ax, &ay, &az, &gx, &gy, &gz);           // Leer IMU
        leer_ak8963(&mx, &my, &mz);                           // Leer mag

        roll_deg  = atan2f(ay, az) * 57.2958f;                // Roll
        pitch_deg = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.2958f;
        yaw_deg   = atan2f(my, mx) * 57.2958f;                // Yaw

        if (yaw_deg < 0) yaw_deg += 360.0f;                   // Normalizar

        const char *punto_cardinal =                         // Cardinal
            (yaw_deg < 45 || yaw_deg >= 315) ? "N" :
            (yaw_deg < 135) ? "E" :
            (yaw_deg < 225) ? "S" : "O";

        printf(
            "Data: %.1f deg (X), %.1f deg (Y), %.1f deg (Z), "
            "%.2f km/h (X), %.2f km/h (Y), %.2f km/h (Z), %.0f (%s)\n",
            roll_deg, pitch_deg, yaw_deg,
            0.0f, 0.0f, 0.0f,
            yaw_deg, punto_cardinal
        );

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}