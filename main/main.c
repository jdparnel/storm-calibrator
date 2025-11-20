#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_heap_caps.h"
#include "lvgl.h"

static const char *TAG = "STORM_CALIBRATOR";

// LCD Pin Configuration for Waveshare ESP32-S3 Touch LCD 7" (Official Waveshare Demo)
#define LCD_H_RES                   (800)
#define LCD_V_RES                   (480)
#define LCD_PIXEL_CLOCK_HZ          (16 * 1000 * 1000)  // 16 MHz (from official demo)
#define LCD_RGB_DISP_IO             (-1)                // Not used
#define LCD_RGB_VSYNC_IO            (3)
#define LCD_RGB_HSYNC_IO            (46)
#define LCD_RGB_DE_IO               (5)
#define LCD_RGB_PCLK_IO             (7)
#define LCD_RGB_DATA0_IO            (14)    // B3
#define LCD_RGB_DATA1_IO            (38)    // B4  
#define LCD_RGB_DATA2_IO            (18)    // B5
#define LCD_RGB_DATA3_IO            (17)    // B6
#define LCD_RGB_DATA4_IO            (10)    // B7
#define LCD_RGB_DATA5_IO            (39)    // G2
#define LCD_RGB_DATA6_IO            (0)     // G3
#define LCD_RGB_DATA7_IO            (45)    // G4
#define LCD_RGB_DATA8_IO            (48)    // G5
#define LCD_RGB_DATA9_IO            (47)    // G6
#define LCD_RGB_DATA10_IO           (21)    // G7
#define LCD_RGB_DATA11_IO           (1)     // R3
#define LCD_RGB_DATA12_IO           (2)     // R4
#define LCD_RGB_DATA13_IO           (42)    // R5
#define LCD_RGB_DATA14_IO           (41)    // R6
#define LCD_RGB_DATA15_IO           (40)    // R7

// ADC Configuration
#define ADC_PRESSURE_CHANNEL    ADC_CHANNEL_5   // GPIO6 (ADC1_CH5)
#define ADC_PRESSURE_UNIT       ADC_UNIT_1
#define ADC_ATTEN               ADC_ATTEN_DB_12 // 0-3.3V range (updated for ESP-IDF 5.x)
#define ADC_BITWIDTH            ADC_BITWIDTH_12 // 12-bit resolution (0-4095)

// Pressure Sensor Configuration - Unidirectional 0-20 inH2O
#define PRESSURE_MIN_MA         4.0f    // 4mA minimum current
#define PRESSURE_MAX_MA         20.0f   // 20mA maximum current  
#define PRESSURE_MIN_INWC       0.0f    // 0 inches water column (zero differential)
#define PRESSURE_MAX_INWC       20.0f   // 20 inches water column (maximum differential)
#define PRESSURE_SAMPLES        10      // Number of samples for moving average

// Global variables for ADC
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t adc_cali_handle = NULL;
static bool adc_calibrated = false;

// Global variables for LCD
static esp_lcd_panel_handle_t panel_handle = NULL;
static lv_disp_t *lv_display = NULL;

// Moving average filter for pressure readings
static float pressure_samples[PRESSURE_SAMPLES];
static int sample_index = 0;
static bool samples_filled = false;

/**
 * @brief LVGL flush callback for RGB LCD
 */
static void lvgl_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map)
{
    esp_lcd_panel_handle_t panel = (esp_lcd_panel_handle_t) drv->user_data;
    int offsetx1 = area->x1;
    int offsetx2 = area->x2;
    int offsety1 = area->y1;
    int offsety2 = area->y2;
    
    // Copy the rendered image to the display framebuffer
    esp_lcd_panel_draw_bitmap(panel, offsetx1, offsety1, offsetx2 + 1, offsety2 + 1, color_map);
    lv_disp_flush_ready(drv);
}

/**
 * @brief Initialize RGB LCD panel
 */
static esp_err_t init_rgb_lcd(void)
{
    ESP_LOGI(TAG, "Initialize RGB LCD panel");
    
    esp_lcd_rgb_panel_config_t panel_config = {
        .data_width = 16, // RGB565 in parallel mode
        .psram_trans_align = 64,
        .num_fbs = 2,
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .disp_gpio_num = LCD_RGB_DISP_IO,
        .pclk_gpio_num = LCD_RGB_PCLK_IO,
        .vsync_gpio_num = LCD_RGB_VSYNC_IO,
        .hsync_gpio_num = LCD_RGB_HSYNC_IO,
        .de_gpio_num = LCD_RGB_DE_IO,
        .data_gpio_nums = {
            LCD_RGB_DATA0_IO, LCD_RGB_DATA1_IO, LCD_RGB_DATA2_IO, LCD_RGB_DATA3_IO,
            LCD_RGB_DATA4_IO, LCD_RGB_DATA5_IO, LCD_RGB_DATA6_IO, LCD_RGB_DATA7_IO,
            LCD_RGB_DATA8_IO, LCD_RGB_DATA9_IO, LCD_RGB_DATA10_IO, LCD_RGB_DATA11_IO,
            LCD_RGB_DATA12_IO, LCD_RGB_DATA13_IO, LCD_RGB_DATA14_IO, LCD_RGB_DATA15_IO,
        },
        .timings = {
            .pclk_hz = LCD_PIXEL_CLOCK_HZ,
            .h_res = LCD_H_RES,
            .v_res = LCD_V_RES,
            .hsync_back_porch = 43,
            .hsync_front_porch = 8,
            .hsync_pulse_width = 1,
            .vsync_back_porch = 12,
            .vsync_front_porch = 4,
            .vsync_pulse_width = 1,
            .flags = {
                .pclk_active_neg = false,
            },
        },
        .flags = {
            .fb_in_psram = true,
        },
    };
    
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    
    return ESP_OK;
}

/**
 * @brief Initialize LVGL display driver
 */
static esp_err_t init_lvgl_display(void)
{
    ESP_LOGI(TAG, "Initialize LVGL");
    
    // Initialize LVGL
    lv_init();
    
    // Create LVGL display
    static lv_disp_draw_buf_t disp_buf;
    uint32_t buffer_size = LCD_H_RES * 50; // Use smaller buffer to save memory
    
    lv_color_t *buf1 = heap_caps_malloc(buffer_size * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    if (buf1 == NULL) {
        ESP_LOGE(TAG, "Failed to allocate LVGL buffer 1");
        return ESP_FAIL;
    }
    
    lv_color_t *buf2 = heap_caps_malloc(buffer_size * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    if (buf2 == NULL) {
        ESP_LOGE(TAG, "Failed to allocate LVGL buffer 2");
        free(buf1);
        return ESP_FAIL;
    }
    
    lv_disp_draw_buf_init(&disp_buf, buf1, buf2, buffer_size);
    
    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = LCD_H_RES;
    disp_drv.ver_res = LCD_V_RES;
    disp_drv.draw_buf = &disp_buf;
    disp_drv.flush_cb = lvgl_flush_cb;
    disp_drv.user_data = panel_handle;
    
    lv_display = lv_disp_drv_register(&disp_drv);
    if (lv_display == NULL) {
        ESP_LOGE(TAG, "Failed to register LVGL display driver");
        return ESP_FAIL;
    }
    
    ESP_LOGI(TAG, "LVGL display driver registered successfully");
    return ESP_OK;
}

/**
 * @brief Create Storm Calibrator home screen
 */
static void create_storm_home_screen(void)
{
    // Create main screen
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_black(), LV_PART_MAIN);
    
    // Create title label
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "Storm Technologies");
    lv_obj_set_style_text_color(title, lv_color_white(), LV_PART_MAIN);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 30);
    
    // Create subtitle
    lv_obj_t *subtitle = lv_label_create(scr);
    lv_label_set_text(subtitle, "Pressure Calibrator");
    lv_obj_set_style_text_color(subtitle, lv_color_white(), LV_PART_MAIN);
    lv_obj_align(subtitle, LV_ALIGN_TOP_MID, 0, 70);
    
    // Create pressure display area
    lv_obj_t *pressure_label = lv_label_create(scr);
    lv_label_set_text(pressure_label, "Pressure: -- inH2O");
    lv_obj_set_style_text_color(pressure_label, lv_color_make(0x00, 0xFF, 0x00), LV_PART_MAIN);
    lv_obj_align(pressure_label, LV_ALIGN_CENTER, 0, 0);
    
    ESP_LOGI(TAG, "Storm home screen created");
}

/**
 * @brief LVGL timer task
 */
static void lvgl_timer_task(void *pvParameters)
{
    while (1) {
        lv_timer_handler();
        vTaskDelay(pdMS_TO_TICKS(5)); // 5ms - handle UI updates
    }
}

/**
 * @brief Initialize ADC calibration
 */
static bool adc_calibration_init(void)
{
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = ADC_PRESSURE_UNIT,
            .atten = ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali_handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme version is %s", "Line Fitting");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = ADC_PRESSURE_UNIT,
            .atten = ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    return calibrated;
}

/**
 * @brief Convert ADC reading to voltage (mV)
 */
static int adc_to_voltage(int adc_reading)
{
    int voltage = 0;
    if (adc_calibrated) {
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc_cali_handle, adc_reading, &voltage));
    } else {
        // Fallback calculation if calibration fails
        voltage = (adc_reading * 3300) / 4095; // 3300mV = 3.3V
    }
    
    // Sanity check - voltage should never exceed 3300mV (3.3V)
    if (voltage > 3300) {
        ESP_LOGW(TAG, "Voltage reading %d mV exceeds maximum 3300mV, clamping", voltage);
        voltage = 3300;
    }
    
    return voltage;
}

/**
 * @brief Convert voltage to current (4-20mA range)
 */
static float voltage_to_current(int voltage_mv)
{
    float voltage_v = voltage_mv / 1000.0f; // Convert mV to V
    // HW-685: 0V = 4mA, 3.3V = 20mA (linear conversion)
    float current_ma = (voltage_v / 3.3f) * 16.0f + 4.0f;
    return current_ma;
}

/**
 * @brief Convert current to pressure (inches water column) - unidirectional 0-20 inH2O
 */
static float current_to_pressure(float current_ma)
{
    // 4mA = 0 inH2O (zero differential), 20mA = 20 inH2O (full scale)
    // Linear conversion: pressure = ((current - 4mA) / 16mA) * 20 inH2O
    float pressure_inwc = ((current_ma - PRESSURE_MIN_MA) / (PRESSURE_MAX_MA - PRESSURE_MIN_MA)) * PRESSURE_MAX_INWC;
    return pressure_inwc;
}

/**
 * @brief Add sample to moving average filter
 */
static float add_pressure_sample(float new_sample)
{
    pressure_samples[sample_index] = new_sample;
    sample_index = (sample_index + 1) % PRESSURE_SAMPLES;
    
    if (sample_index == 0) {
        samples_filled = true;
    }
    
    // Calculate average
    float sum = 0.0f;
    int count = samples_filled ? PRESSURE_SAMPLES : sample_index;
    
    for (int i = 0; i < count; i++) {
        sum += pressure_samples[i];
    }
    
    return sum / count;
}

/**
 * @brief Read pressure from ADC and convert to engineering units
 */
static float read_pressure(void)
{
    int adc_reading = 0;
    
    // Read ADC
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_PRESSURE_CHANNEL, &adc_reading));
    
    // Convert to voltage
    int voltage_mv = adc_to_voltage(adc_reading);
    float voltage_v = voltage_mv / 1000.0f;
    
    // Convert to current
    float current_ma = voltage_to_current(voltage_mv);
    
    // Convert to pressure
    float pressure_inwc = current_to_pressure(current_ma);
    
    // Apply moving average filter
    float filtered_pressure = add_pressure_sample(pressure_inwc);
    
    // Back-calculate what voltage should be for verification
    // Expected current for this pressure: 4mA + (pressure/20inH2O * 16mA)
    float expected_current = PRESSURE_MIN_MA + (filtered_pressure / PRESSURE_MAX_INWC) * (PRESSURE_MAX_MA - PRESSURE_MIN_MA);
    // Expected voltage: (current - 4mA) / 16mA * 3.3V
    float expected_voltage = ((expected_current - PRESSURE_MIN_MA) / (PRESSURE_MAX_MA - PRESSURE_MIN_MA)) * 3.3f;
    
    // Calculate percentage of full scale
    float pressure_percent = (filtered_pressure / PRESSURE_MAX_INWC) * 100.0f;
    float current_percent = ((current_ma - PRESSURE_MIN_MA) / (PRESSURE_MAX_MA - PRESSURE_MIN_MA)) * 100.0f;
    
    // Detailed logging for calibration
    ESP_LOGI(TAG, "=== ADC Reading ===");
    ESP_LOGI(TAG, "Raw ADC: %d/4095 (%.1f%%)", adc_reading, (adc_reading/4095.0f)*100.0f);
    ESP_LOGI(TAG, "Measured: %.3fV (%.0fmV)", voltage_v, (float)voltage_mv);
    ESP_LOGI(TAG, "Current: %.2fmA (%.1f%% of 4-20mA range)", current_ma, current_percent);
    ESP_LOGI(TAG, "Pressure: %.3f inH2O (%.1f%% of 0-20 inH2O)", filtered_pressure, pressure_percent);
    ESP_LOGI(TAG, "Expected: %.2fmA should give %.3fV", expected_current, expected_voltage);
    ESP_LOGI(TAG, "Voltage Error: %.3fV (adjust HW-685 if needed)", voltage_v - expected_voltage);
    ESP_LOGI(TAG, "Zero Check: 4.00mA = 0.000inH2O should be 0.000V");
    ESP_LOGI(TAG, "Full Check: 20.00mA = 20.000inH2O should be 3.300V");
    ESP_LOGI(TAG, "================");
    
    return filtered_pressure;
}

/**
 * @brief Initialize ADC for pressure sensor
 */
static esp_err_t init_pressure_adc(void)
{
    // Configure ADC
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_PRESSURE_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    // Configure ADC channel
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH,
        .atten = ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_PRESSURE_CHANNEL, &config));

    // Initialize calibration
    adc_calibrated = adc_calibration_init();
    if (adc_calibrated) {
        ESP_LOGI(TAG, "ADC calibration successful");
    } else {
        ESP_LOGW(TAG, "ADC calibration failed, using linear approximation");
    }

    ESP_LOGI(TAG, "Pressure ADC initialized on GPIO6 (ADC1_CH5)");
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting Storm Calibrator for Waveshare ESP32-S3 Touch LCD 7\"");
    ESP_LOGI(TAG, "ESP-IDF version: %s", esp_get_idf_version());
    
    // Print chip information
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);
    ESP_LOGI(TAG, "This is %s chip with %d CPU core(s), WiFi%s%s, ",
            CONFIG_IDF_TARGET,
            chip_info.cores,
            (chip_info.features & CHIP_FEATURE_BT) ? "/BT" : "",
            (chip_info.features & CHIP_FEATURE_BLE) ? "/BLE" : "");
    
    ESP_LOGI(TAG, "Silicon revision %d, ", chip_info.revision);
    
    uint32_t flash_size;
    esp_flash_get_size(NULL, &flash_size);
    ESP_LOGI(TAG, "%ldMB %s flash", 
            flash_size / (1024 * 1024),
            (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
    
    // Initialize pressure sensor ADC
    ESP_LOGI(TAG, "Initializing pressure sensor...");
    esp_err_t ret = init_pressure_adc();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize pressure ADC: %s", esp_err_to_name(ret));
        return;
    }
    
    // Initialize RGB LCD panel
    ESP_LOGI(TAG, "Initializing RGB LCD...");
    ret = init_rgb_lcd();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize RGB LCD: %s", esp_err_to_name(ret));
        return;
    }
    
    // Initialize LVGL display
    ESP_LOGI(TAG, "Initializing LVGL display...");
    ret = init_lvgl_display();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize LVGL display: %s", esp_err_to_name(ret));
        return;
    }
    
    // Create Storm Calibrator home screen
    create_storm_home_screen();
    
    // Start LVGL timer task
    xTaskCreate(lvgl_timer_task, "LVGL Timer", 8192, NULL, 5, NULL);
    
    ESP_LOGI(TAG, "Storm Calibrator initialized successfully!");
    ESP_LOGI(TAG, "Reading pressure from Dwyer 616D (0-20 inH2O unidirectional)...");
    
    // Main application loop - read pressure every 2 seconds for calibration
    while (1) {
        float pressure = read_pressure();
        
        // Use the pressure value to avoid unused variable warning
        (void)pressure;
        
        // Additional status every 5 readings (10 seconds)
        static int reading_count = 0;
        reading_count++;
        if (reading_count >= 5) {
            ESP_LOGI(TAG, "*** Storm Calibrator Status: %d samples averaged ***", 
                     samples_filled ? PRESSURE_SAMPLES : (sample_index == 0 ? PRESSURE_SAMPLES : sample_index));
            reading_count = 0;
        }
        
        vTaskDelay(pdMS_TO_TICKS(2000)); // Back to 2 second readings
    }
}