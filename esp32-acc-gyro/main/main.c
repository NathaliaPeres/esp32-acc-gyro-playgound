#include <stdio.h>
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_MASTER_NUM I2C_NUM_0
#define MPU6050_ADDR 0x68

void i2c_master_init();
esp_err_t i2c_write_byte(uint8_t reg, uint8_t data);
esp_err_t mpu6050_init();
esp_err_t mpu6050_read_accel(int16_t *ax, int16_t *ay, int16_t *az);


void app_main()
{
    i2c_master_init();

    if (mpu6050_init() != ESP_OK) {
        printf("Erro ao iniciar MPU6050\n");
        return;
    }

    printf("MPU6050 pronto!\n");

    while (1)
    {
        int16_t ax, ay, az;

        if (mpu6050_read_accel(&ax, &ay, &az) == ESP_OK)
        {
            printf("AX: %d AY: %d AZ: %d\n", ax, ay, az);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void i2c_master_init()
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = 21,
        .scl_io_num = 22,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000
    };

    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

esp_err_t i2c_write_byte(uint8_t reg, uint8_t data)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);

    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_WRITE, true);

    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);

    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, 1000 / portTICK_PERIOD_MS);

    i2c_cmd_link_delete(cmd);

    return ret;
}

esp_err_t i2c_read_bytes(uint8_t reg, uint8_t *data, size_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);

    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_READ, true);

    if (len > 1) {
        i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
    }

    i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, 1000 / portTICK_PERIOD_MS);

    i2c_cmd_link_delete(cmd);

    return ret;
}

esp_err_t mpu6050_init()
{
    esp_err_t ret;

    // 1. Acordar o sensor (sair do sleep)
    ret = i2c_write_byte(0x6B, 0x00);
    if (ret != ESP_OK) return ret;

    // 2. Configurar giroscópio (±250 °/s)
    ret = i2c_write_byte(0x1B, 0x00);
    if (ret != ESP_OK) return ret;

    // 3. Configurar acelerômetro (±2g)
    ret = i2c_write_byte(0x1C, 0x00);
    if (ret != ESP_OK) return ret;

    // 4. Filtro (DLPF ~44Hz)
    ret = i2c_write_byte(0x1A, 0x03);
    if (ret != ESP_OK) return ret;

    return ESP_OK;
}

esp_err_t mpu6050_read_accel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t data[6];

    esp_err_t ret = i2c_read_bytes(0x3B, data, 6);
    if (ret != ESP_OK) return ret;

    *ax = (data[0] << 8) | data[1];
    *ay = (data[2] << 8) | data[3];
    *az = (data[4] << 8) | data[5];

    return ESP_OK;
}