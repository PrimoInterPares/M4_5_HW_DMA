#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "soc/soc_caps.h"

#define ADC_GPIO_PIN        4
#define ADC_CHANNEL         ADC_CHANNEL_3
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_SAMPLE_FREQ_HZ  20000
#define ADC_FRAME_SIZE      256
#define ADC_BUF_SIZE        (ADC_FRAME_SIZE * SOC_ADC_DIGI_RESULT_BYTES)

#define UART_PORT           UART_NUM_0
#define UART_TX_PIN         43
#define UART_RX_PIN         44
#define UART_BAUD           115200
#define UART_BUF_SIZE       512

static const char *TAG = "ADC_DMA";

static adc_continuous_handle_t adc_handle = NULL;
static adc_cali_handle_t       cali_handle = NULL;
static bool                    cali_ok     = false;

static uint8_t adc_raw_buf[ADC_BUF_SIZE];

static void adc_calibration_init(void) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .chan     = ADC_CHANNEL,
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_12,
    };
    esp_err_t err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle);
    if (err == ESP_OK) {
        cali_ok = true;
        ESP_LOGI(TAG, "Калібрування: Curve Fitting (точне)");
        return;
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_12,
    };
    esp_err_t err = adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle);
    if (err == ESP_OK) {
        cali_ok = true;
        ESP_LOGI(TAG, "Калібрування: Line Fitting");
        return;
    }
#endif

    ESP_LOGW(TAG, "Калібрування недоступне — використовуємо сирі значення АЦП");
    cali_ok = false;
}

static void adc_calibration_deinit(void) {
    if (!cali_ok || cali_handle == NULL) return;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_delete_scheme_curve_fitting(cali_handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_delete_scheme_line_fitting(cali_handle);
#endif
}

static void adc_continuous_init(void) {
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = ADC_BUF_SIZE * 4,
        .conv_frame_size    = ADC_BUF_SIZE,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_continuous_config_t adc_cfg = {
        .sample_freq_hz = ADC_SAMPLE_FREQ_HZ,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
        .pattern_num    = 1,
        .adc_pattern    = (adc_digi_pattern_config_t[]) {{
            .atten     = ADC_ATTEN,
            .channel   = ADC_CHANNEL,
            .unit      = ADC_UNIT_1,
            .bit_width = ADC_BITWIDTH_12,
        }},
    };
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &adc_cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));

    ESP_LOGI(TAG, "ADC Continuous: GPIO%d, канал %d, %d Гц, %d відліків/кадр",
             ADC_GPIO_PIN, ADC_CHANNEL, ADC_SAMPLE_FREQ_HZ, ADC_FRAME_SIZE);
}

static void uart_dma_init(void) {
    uart_config_t uart_cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT,
        UART_TX_PIN, UART_RX_PIN,
        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT,
        UART_BUF_SIZE,
        UART_BUF_SIZE,
        0, NULL, 0));

    ESP_LOGI(TAG, "UART%d: %d baud, TX=GPIO%d, RX=GPIO%d (DMA enabled)",
             UART_PORT, UART_BAUD, UART_TX_PIN, UART_RX_PIN);
}

static void uart_send(const char *str) {
    uart_write_bytes(UART_PORT, str, strlen(str));
}

static void adc_uart_task(void *pvParameters) {
    ESP_LOGI(TAG, "adc_uart_task: старт");

    uart_send("\r\n=== ESP32-S3 ADC DMA + UART DMA ===\r\n");
    uart_send("GPIO\tКанал\tСирий\tСередн\tНапруга(мВ)\r\n");
    uart_send("----\t-----\t-----\t------\t-----------\r\n");

    uint32_t out_len     = 0;
    uint32_t sample_count = 0;

    while (1) {
        esp_err_t err = adc_continuous_read(
            adc_handle,
            adc_raw_buf,
            ADC_BUF_SIZE,
            &out_len,
            pdMS_TO_TICKS(1000)
        );

        if (err == ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "ADC timeout — сигнал відсутній або пін не підключено");
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ADC read error: 0x%x", err);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        uint32_t sum       = 0;
        uint32_t valid     = 0;
        uint32_t raw_first = 0;

        uint32_t num_results = out_len / SOC_ADC_DIGI_RESULT_BYTES;

        for (uint32_t i = 0; i < num_results; i++) {
            adc_digi_output_data_t *p =
                (adc_digi_output_data_t *)&adc_raw_buf[i * SOC_ADC_DIGI_RESULT_BYTES];

            if (p->type2.channel != ADC_CHANNEL) continue;

            uint32_t raw = p->type2.data;
            if (i == 0) raw_first = raw;
            sum   += raw;
            valid++;
        }

        if (valid == 0) {
            ESP_LOGW(TAG, "Жодного валідного відліку з каналу %d", ADC_CHANNEL);
            continue;
        }

        uint32_t avg_raw = sum / valid;

        int voltage_mv = 0;
        if (cali_ok) {
            adc_cali_raw_to_voltage(cali_handle, (int)avg_raw, &voltage_mv);
        } else {
            voltage_mv = (int)(avg_raw * 3300 / 4095);
        }

        sample_count++;

        char line[128];
        snprintf(line, sizeof(line),
            "[%5lu] GPIO%d\tCH%d\t%4lu\t%4lu\t%d мВ\r\n",
            (unsigned long)sample_count,
            ADC_GPIO_PIN,
            ADC_CHANNEL,
            (unsigned long)raw_first,
            (unsigned long)avg_raw,
            voltage_mv
        );

        uart_send(line);

        ESP_LOGI(TAG, "GPIO%d CH%d | raw=%lu avg=%lu | %d мВ | valid=%lu/%lu",
                 ADC_GPIO_PIN, ADC_CHANNEL,
                 (unsigned long)raw_first,
                 (unsigned long)avg_raw,
                 voltage_mv,
                 (unsigned long)valid,
                 (unsigned long)num_results);

        vTaskDelay(pdMS_TO_TICKS(200));
    }

    vTaskDelete(NULL);
}

void app_main(void) {
    ESP_LOGI(TAG, "=== Старт: ADC DMA + UART DMA ===");

    adc_calibration_init();
    uart_dma_init();
    adc_continuous_init();

    xTaskCreate(adc_uart_task, "adc_uart", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Задача запущена. Підключи потенціометр до GPIO%d.", ADC_GPIO_PIN);
}
