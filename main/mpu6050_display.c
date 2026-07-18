#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h" // For exact microsecond tracking
#include "freertos/ringbuf.h" // ESP-IDF ring buffer driver component

#include <math.h> // Required for sin, cos, and log calculations

// --- CYD XPT2046 Touch Controller Mappings ---
#define PIN_NUM_TOUCH_CS     33
#define PIN_NUM_TOUCH_IRQ    36

// --- FFT Configuration Definitions ---
#define FFT_SIZE             32   // Reduced from 64 to 32 for 2x faster raw throughput
#define SAMPLING_FREQ        1000 // Still 1kHz hardware sensor rate

// Dual UI View Tracking Matrix
typedef enum {
    VIEW_OSCILLOSCOPE = 0,
    VIEW_FFT_SPECTRUM
} display_view_t;

volatile display_view_t current_view = VIEW_OSCILLOSCOPE;
spi_device_handle_t spi_touch_handle;


bool is_screen_touched(void);
void compute_fft(float *real, float *imag, int n);


static const char *TAG = "MPU6050_CYD_PLOT";

// --- CYD CN1 Port I2C Pins ---
#define I2C_SDA_PIN          27
#define I2C_SCL_PIN          22
#define I2C_PORT_NUM         I2C_NUM_0
#define MPU6050_ADDR         0x68
#define REG_PWR_MGMT_1       0x6B
#define REG_ACCEL_XOUT_H     0x3B

// --- CYD ILI9341 SPI Screen Pins ---
#define LCD_HOST             SPI2_HOST
#define PIN_NUM_MISO         12
#define PIN_NUM_MOSI         13
#define PIN_NUM_CLK          14
#define PIN_NUM_CS           15
#define PIN_NUM_DC           2
#define PIN_NUM_RST          -1 // Connected to ESP32 EN/Reset system pin
#define PIN_NUM_BCKL         21

// --- Screen Display Dimensions ---
#define SCREEN_WIDTH         320
#define SCREEN_HEIGHT        240
#define GRAPH_Y_CENTER       120 // Midpoint of the screen for 0g

// Global Driver Handles
i2c_master_dev_handle_t mpu_device_handle;
spi_device_handle_t spi_display_handle;

// Rolling data buffer for the graph width
int16_t plot_buffer[SCREEN_WIDTH] = {0};

/**
 * @brief Write commands directly to the ILI9341 controller via SPI
 */
void lcd_send_cmd(const uint8_t cmd) {
    gpio_set_level(PIN_NUM_DC, 0); // DC Low = Command
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &cmd,
    };
    spi_device_polling_transmit(spi_display_handle, &t);
}

void lcd_send_data(const uint8_t *data, int len) {
    if (len == 0) return;
    gpio_set_level(PIN_NUM_DC, 1); // DC High = Data
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = data,
    };
    spi_device_polling_transmit(spi_display_handle, &t);
}


/**
 * @brief Define active visual rendering bounds on the screen
 */
void lcd_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
    uint8_t caset[4] = { x1 >> 8, x1 & 0xFF, x2 >> 8, x2 & 0xFF };
    uint8_t raset[4] = { y1 >> 8, y1 & 0xFF, y2 >> 8, y2 & 0xFF };
    lcd_send_cmd(0x2A); // Column Address Set
    lcd_send_data(caset, 4);
    lcd_send_cmd(0x2B); // Row Address Set
    lcd_send_data(raset, 4);
    lcd_send_cmd(0x2C); // Write to RAM
}

/**
 * @brief Draw a single pixel with explicit 16-bit RGB565 color data
 */
void lcd_draw_pixel(uint16_t x, uint16_t y, uint16_t color) {
    if (x >= SCREEN_WIDTH || y >= SCREEN_HEIGHT) return;
    uint8_t data[2] = { color >> 8, color & 0xFF };
    lcd_set_window(x, y, x, y);
    lcd_send_data(data, 2);
}

/**
 * @brief Clear a vertical stripe to wipe out preceding old waveform trails
 */
void lcd_clear_vertical_line(uint16_t x, uint16_t color) {
    if (x >= SCREEN_WIDTH) return;
    uint8_t line_buffer[SCREEN_HEIGHT * 2];
    for (int i = 0; i < SCREEN_HEIGHT * 2; i += 2) {
        line_buffer[i] = color >> 8;
        line_buffer[i+1] = color & 0xFF;
    }
    lcd_set_window(x, 0, x, SCREEN_HEIGHT - 1);
    lcd_send_data(line_buffer, sizeof(line_buffer));
}

/**
 * @brief Standard hardware initialization sequence for ILI9341 displays
 */
void init_ili9341_screen(void) {
    // Configure DC Control pin
    gpio_reset_pin(PIN_NUM_DC);
    gpio_set_direction(PIN_NUM_DC, GPIO_MODE_OUTPUT);
    
    // Enable Screen Backlight
    gpio_reset_pin(PIN_NUM_BCKL);
    gpio_set_direction(PIN_NUM_BCKL, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_NUM_BCKL, 1);

    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_NUM_MISO,
        .mosi_io_num = PIN_NUM_MOSI,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SCREEN_WIDTH * SCREEN_HEIGHT * 2
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 26000000,           // 26 MHz SPI speed
        .mode = 0,                            // SPI Mode 0
        .spics_io_num = PIN_NUM_CS,
        .queue_size = 7,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &devcfg, &spi_display_handle));

    // --- Hard-Reset Native Registers ---
    lcd_send_cmd(0x01); // Software Reset
    vTaskDelay(pdMS_TO_TICKS(150));

    // --- Critical Resolution Mapping Order ---
    lcd_send_cmd(0x36); // MADCTL (Memory Access Control command)
    // 0xE8 or 0x28 are the standard Landscape mapping parameters for CYD
    uint8_t madctl_landscape_param = 0xE8; 
    lcd_send_data(&madctl_landscape_param, 1);

    lcd_send_cmd(0x3A); // Interface Pixel Format
    uint8_t pixel_format = 0x55; // Set color depth to 16-bit/pixel (RGB565)
    lcd_send_data(&pixel_format, 1);

    // Wake display controller and turn display on
    lcd_send_cmd(0x11); // Sleep Out
    vTaskDelay(pdMS_TO_TICKS(150));
    lcd_send_cmd(0x29); // Display On
    vTaskDelay(pdMS_TO_TICKS(50));
    
    // Initial clear screen to black background color across the wide axis
    for (int x = 0; x < SCREEN_WIDTH; x++) {
        lcd_clear_vertical_line(x, 0x0000);
    }
    ESP_LOGI(TAG, "CYD Screen memory successfully re-mapped to Landscape.");
}


/**
 * @brief Initialize configured I2C Master Bus for MPU6050
 */
// --- New MPU6050 Configuration Registers ---
#define REG_SMPLRT_DIV       0x19   // Sample Rate Divider Register
#define REG_CONFIG           0x1A   // General Configuration (DLPF setting)
void init_i2c_mpu6050(void) {
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT_NUM,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &mpu_device_handle));

    // Use array pointers for proper buffer initialization
    uint8_t wake_cmd[] = {REG_PWR_MGMT_1, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_device_handle, wake_cmd, sizeof(wake_cmd), -1));

    // Configure the Digital Low Pass Filter (DLPF) to 8kHz mode
    uint8_t config_cmd[] = {REG_CONFIG, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_device_handle, config_cmd, sizeof(config_cmd), -1));

    // Set sample rate divider: 8kHz / (1 + 7) = 1kHz
    uint8_t rate_cmd[] = {REG_SMPLRT_DIV, 0x07};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_device_handle, rate_cmd, sizeof(rate_cmd), -1));

    ESP_LOGI(TAG, "MPU6050 hard-configured to a true 1kHz sampling rate.");
}


/**
 * @brief Background hardware sampling task plotting real-time variables to screen
 */
// --- Multi-channel Plotting Variables ---
// Store the previous Y positions for each axis to properly clear old data trails
/**
 * @brief Draw a continuous line between two points using Bresenham's Algorithm
 */
void lcd_draw_line(int x0, int y0, int x1, int y1, uint16_t color) {
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (1) {
        lcd_draw_pixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
}



// --- Standard Minimal 5x7 Bitmap Font Table ---
// --- Complete 5x7 Bitmap Font Table ---
// This contains the pixel maps for all characters used in our UI labels
// --- Extended 5x7 Bitmap Font Table ---
// Includes letters, numbers, signs, and punctuation
// --- Complete 5x7 Bitmap Font Table ---
// Populated with letters for both "Accel X Y Z" and "FFT Frequency Spectrum"
// --- Complete 5x7 Bitmap Font Table ---
// --- Complete 5x7 Bitmap Font Table ---
const uint8_t font_5x7[128][5] = {
    ['A'] = {0x7E, 0x11, 0x11, 0x11, 0x7E},
    ['X'] = {0x63, 0x14, 0x08, 0x14, 0x63},
    ['Y'] = {0x07, 0x08, 0x70, 0x08, 0x07},
    ['Z'] = {0x61, 0x51, 0x49, 0x45, 0x43},
    ['F'] = {0x7F, 0x09, 0x09, 0x01, 0x01}, 
    ['S'] = {0x46, 0x49, 0x49, 0x49, 0x31}, 
    ['P'] = {0x7F, 0x09, 0x09, 0x09, 0x06}, // Added 'P'
    ['H'] = {0x7F, 0x08, 0x08, 0x08, 0x7F}, // Added 'H'
    [':'] = {0x00, 0x00, 0x24, 0x00, 0x00},
    [' '] = {0x00, 0x00, 0x00, 0x00, 0x00},
    ['a'] = {0x20, 0x54, 0x54, 0x54, 0x78},
    ['c'] = {0x38, 0x44, 0x44, 0x44, 0x20},
    ['e'] = {0x38, 0x54, 0x54, 0x54, 0x18},
    ['l'] = {0x00, 0x41, 0x7F, 0x40, 0x00},
    ['x'] = {0x44, 0x28, 0x10, 0x28, 0x44},
    ['r'] = {0x7C, 0x08, 0x04, 0x04, 0x08}, 
    ['q'] = {0x18, 0x24, 0x24, 0x18, 0x7F}, 
    ['u'] = {0x3C, 0x40, 0x40, 0x20, 0x7C}, 
    ['n'] = {0x7C, 0x08, 0x04, 0x04, 0x78}, 
    ['y'] = {0x4C, 0x50, 0x50, 0x50, 0x3C}, 
    ['p'] = {0x7F, 0x24, 0x24, 0x24, 0x18}, 
    ['t'] = {0x04, 0x7F, 0x44, 0x40, 0x20},  
    ['m'] = {0x7C, 0x04, 0x18, 0x04, 0x78},
    ['o'] = {0x38, 0x44, 0x44, 0x44, 0x38}, 
    ['k'] = {0x7F, 0x08, 0x14, 0x22, 0x41}, // Added 'k'
    ['z'] = {0x44, 0x64, 0x54, 0x4C, 0x44}, // Added 'z'
    ['-'] = {0x08, 0x08, 0x08, 0x08, 0x08}, 
    ['.'] = {0x00, 0x60, 0x60, 0x00, 0x00}, 
    ['0'] = {0x3E, 0x51, 0x49, 0x45, 0x3E},
    ['1'] = {0x00, 0x42, 0x7F, 0x40, 0x00},
    ['2'] = {0x42, 0x61, 0x51, 0x49, 0x46},
    ['3'] = {0x21, 0x41, 0x45, 0x4B, 0x31},
    ['4'] = {0x18, 0x14, 0x12, 0x7F, 0x10},
    ['5'] = {0x27, 0x45, 0x45, 0x45, 0x39},
    ['6'] = {0x3C, 0x4A, 0x49, 0x49, 0x30},
    ['7'] = {0x01, 0x71, 0x09, 0x05, 0x03},
    ['8'] = {0x36, 0x49, 0x49, 0x49, 0x36},
    ['9'] = {0x06, 0x49, 0x49, 0x29, 0x1E}
};





/**
 * @brief Draw a single character using the 5x7 bitmap font table
 */
void lcd_draw_char(int x, int y, char c, uint16_t color) {
    if (c > 127) return;
    
    // Clear a solid black bounding box for this single character before rendering it
    // This perfectly erases any previous text characters underneath it
    uint8_t black_pixel[2] = {0x00, 0x00};
    lcd_set_window(x, y, x + 11, y + 13); // Bounds for a 2x scaled 5x7 character block
    for (int p = 0; p < 12 * 14; p++) {
        lcd_send_data(black_pixel, 2);
    }
    
    // Draw the actual font lines on top of the fresh black block
    for (int i = 0; i < 5; i++) {
        uint8_t line = font_5x7[(uint8_t)c][i];
        for (int j = 0; j < 7; j++) {
            if (line & (1 << j)) {
                // Scale character up 2x for readability on a small screen
                lcd_draw_pixel(x + (i * 2),     y + (j * 2),     color);
                lcd_draw_pixel(x + (i * 2) + 1, y + (j * 2),     color);
                lcd_draw_pixel(x + (i * 2),     y + (j * 2) + 1, color);
                lcd_draw_pixel(x + (i * 2) + 1, y + (j * 2) + 1, color);
            }
        }
    }
}


/**
 * @brief Print a string of text to the screen
 */
void lcd_print(int x, int y, const char *str, uint16_t color) {
    while (*str) {
        lcd_draw_char(x, y, *str++, color);
        x += 14; // Advance 14 pixels horizontally per character (5x2 scale + spacing)
    }
}



#define GRAPH_Y_MIN_BOUND     35  // Safe zone below top text labels
#define GRAPH_Y_MAX_BOUND    210  // Safe zone above bottom numeric indicators
#define TEXT_Y_BOTTOM        218  // Baseline row height for metrics text string


/**
 * @brief Redraws the static grid lines for a single vertical line index
 *        Color 0x2104 represents a dim background grey color
 */
void draw_grid_line_patch(int x, uint16_t grid_color) {
    if (x % 4 < 2) { 
        lcd_draw_pixel(x, GRAPH_Y_CENTER, grid_color);
        if (GRAPH_Y_CENTER - 40 >= GRAPH_Y_MIN_BOUND) lcd_draw_pixel(x, GRAPH_Y_CENTER - 40, grid_color);
        if (GRAPH_Y_CENTER + 40 < GRAPH_Y_MAX_BOUND)  lcd_draw_pixel(x, GRAPH_Y_CENTER + 40, grid_color);
    }
    
    if (x % 40 == 0) {
        for (int y = GRAPH_Y_MIN_BOUND; y < GRAPH_Y_MAX_BOUND; y += 4) {
            lcd_draw_pixel(x, y, grid_color);
        }
    }
}


/**
 * @brief Draw persistent text headers in the corner of the display canvas
 */
void draw_ui_labels(void) {
    lcd_print(10, 10, "Accel X", 0x07E0); // Green label
    lcd_print(120, 10, "Y", 0x07FF);       // Cyan label
    lcd_print(160, 10, "Z", 0xF800);       // Red label
}


#define ACCEL_SCALE_DIVISOR   600 
#define DARK_GREY             0x2104

// --- Data Types & Buffers ---
typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
} imu_sample_t;

// Global Handles
i2c_master_dev_handle_t mpu_device_handle;
spi_device_handle_t spi_display_handle;
RingbufHandle_t imu_ring_buffer = NULL;

// Display tracking vectors
uint16_t prev_y_x[SCREEN_WIDTH] = {GRAPH_Y_CENTER};
uint16_t prev_y_y[SCREEN_WIDTH] = {GRAPH_Y_CENTER};
uint16_t prev_y_z[SCREEN_WIDTH] = {GRAPH_Y_CENTER};
int current_x = 0;

/**
 * @brief TASK 1: Strict 1kHz Sensor Polling Task
 *        This task handles I2C ONLY. It is completely isolated from the screen.
 */
void imu_1khz_sampling_task(void *pvParameters) {
    uint8_t data_buf[6];
    uint8_t reg_start = REG_ACCEL_XOUT_H;
    
    // Acquire the current hardware clock timestamp in microseconds
    int64_t next_wake_time = esp_timer_get_time();

    while (1) {
        // Read 6 bytes over I2C (Takes ~180-200 microseconds at 400kHz)
        esp_err_t err = i2c_master_transmit_receive(mpu_device_handle, &reg_start, 1, data_buf, 6, -1);
        
        if (err == ESP_OK) {
            imu_sample_t sample;
            sample.ax = (data_buf[0] << 8) | data_buf[1];
            sample.ay = (data_buf[2] << 8) | data_buf[3];
            sample.az = (data_buf[4] << 8) | data_buf[5];

            // Push sample into the ring buffer. Non-blocking call.
            // If the buffer is full, it drops the oldest sample to avoid stalling this loop.
            xRingbufferSend(imu_ring_buffer, &sample, sizeof(sample), 0);
        }

        // Exact microsecond pacing: Force task to sleep until exactly 1,000us have passed
        next_wake_time += 1000;
        int64_t current_time = esp_timer_get_time();
        int64_t delay_us = next_wake_time - current_time;

        if (delay_us > 0) {
            // High-precision underlying hardware delay
            esp_rom_delay_us(delay_us); 
        } else {
            // If a delay goes negative, the I2C bus lagged. Skip the sleep step to catch up.
            next_wake_time = current_time; 
        }
    }
}



/**
 * @brief Draws static horizontal frequency tick markings and numeric identifiers
 *        for the 0Hz to 500Hz Nyquist spectrum window.
 */
void draw_fft_x_scale(void) {
    uint16_t axis_color = 0x5AEB; // Clean muted grey color for the scale lines
    
    // Draw a continuous horizontal baseline axis under the graph bounds
    lcd_set_window(10, GRAPH_Y_MAX_BOUND + 2, 310, GRAPH_Y_MAX_BOUND + 2);
    uint8_t axis_line_bytes[300 * 2];
    for (int i = 0; i < 300 * 2; i += 2) {
        axis_line_bytes[i]   = axis_color >> 8;
        axis_line_bytes[i+1] = axis_color & 0xFF;
    }
    lcd_send_data(axis_line_bytes, sizeof(axis_line_bytes));

    // Print explicit frequency bucket indicators matched to column positions
    // Spacing multiplier: 15 + ((bin - 1) * 18) matches our start_x_pos layout formula
    lcd_print(10,  GRAPH_Y_MAX_BOUND + 6, "0",   axis_color);   // 0Hz baseline bin
    lcd_print(70,  GRAPH_Y_MAX_BOUND + 6, "125", axis_color); // ~4th bin marker
    lcd_print(142, GRAPH_Y_MAX_BOUND + 6, "250", axis_color); // ~8th bin marker (Center)
    lcd_print(214, GRAPH_Y_MAX_BOUND + 6, "375", axis_color); // ~12th bin marker
    lcd_print(275, GRAPH_Y_MAX_BOUND + 6, "500Hz", axis_color); // 15th bin edge (Nyquist Max)

    // Draw little vertical tick marks above each number indicator
    lcd_draw_pixel(15,  GRAPH_Y_MAX_BOUND + 3, axis_color);
    lcd_draw_pixel(77,  GRAPH_Y_MAX_BOUND + 3, axis_color);
    lcd_draw_pixel(149, GRAPH_Y_MAX_BOUND + 3, axis_color);
    lcd_draw_pixel(221, GRAPH_Y_MAX_BOUND + 3, axis_color);
    lcd_draw_pixel(285, GRAPH_Y_MAX_BOUND + 3, axis_color);
}


/**
 * @brief TASK 2: Asynchronous SPI Rendering Task
 *        This task reads accumulated data from the ring buffer and flushes it to the screen.
 */
// Local FFT cache arrays for X, Y, Z acceleration components
float fft_real_x[FFT_SIZE], fft_imag_x[FFT_SIZE];
float fft_real_y[FFT_SIZE], fft_imag_y[FFT_SIZE];
float fft_real_z[FFT_SIZE], fft_imag_z[FFT_SIZE];

// Track the previous peak dot Y coordinates to erase them efficiently on the next frame
int prev_peak_x_y[FFT_SIZE / 2] = {GRAPH_Y_MAX_BOUND};
int prev_peak_y_y[FFT_SIZE / 2] = {GRAPH_Y_MAX_BOUND};
int prev_peak_z_y[FFT_SIZE / 2] = {GRAPH_Y_MAX_BOUND};

void spi_display_rendering_task(void *pvParameters) {
    int last_x = SCREEN_WIDTH - 1;
    draw_ui_labels();
    int points_drawn = 0;
    int stride_counter = 0; // Tracks when to refresh the screen layout

    // Track running accumulators to compute and strip out the DC Gravity components
    float dc_offset_x = 0, dc_offset_y = 0, dc_offset_z = 0;

    while (1) {
        // --- Screen Touch Detection ---
        if (is_screen_touched()) {
            // Clear the entire active workspace screen canvas to a black background
            for (int x = 0; x < SCREEN_WIDTH; x++) {
                lcd_clear_vertical_line(x, 0x0000);
            }

            // Toggle the display mode view state 
            if (current_view == VIEW_OSCILLOSCOPE) {
                current_view = VIEW_FFT_SPECTRUM;
                lcd_print(10, 10, "FFt", 0xFFFF);
                
                // Render the static baseline frequency axis scale
                draw_fft_x_scale(); 
            } else {
                current_view = VIEW_OSCILLOSCOPE;
                draw_ui_labels();
            }

            // Hardware release lock loop to wait for finger lifting
            int release_debounce = 0;
            while (release_debounce < 5) {
                uint8_t touch_clear_cmd = 0x80;
                spi_transaction_t t = {
                    .length = 8,
                    .tx_buffer = &touch_clear_cmd,
                };
                spi_device_polling_transmit(spi_touch_handle, &t);
                
                vTaskDelay(pdMS_TO_TICKS(20));
                
                if (gpio_get_level(PIN_NUM_TOUCH_IRQ) == 1) {
                    release_debounce++;
                } else {
                    release_debounce = 0;
                }
            }
            
            vTaskDelay(pdMS_TO_TICKS(100));
            current_x = 0;
            last_x = SCREEN_WIDTH - 1;
        }


        size_t item_size;
        imu_sample_t *sample = (imu_sample_t *)xRingbufferReceive(imu_ring_buffer, &item_size, 0);

        if (sample != NULL) {
            float raw_fx = sample->ax / 16384.0;
            float raw_fy = sample->ay / 16384.0;
            float raw_fz = sample->az / 16384.0;

            dc_offset_x = (dc_offset_x * 0.99) + (raw_fx * 0.01);
            dc_offset_y = (dc_offset_y * 0.99) + (raw_fy * 0.01);
            dc_offset_z = (dc_offset_z * 0.99) + (raw_fz * 0.01);

            // --- HIGH SPEED SLIDING WINDOW SHIFT ---
            // Move oldest history indexes down 1 position to make room for new incoming points
            for (int s = 0; s < FFT_SIZE - 1; s++) {
                fft_real_x[s] = fft_real_x[s + 1]; fft_imag_x[s] = fft_imag_x[s + 1];
                fft_real_y[s] = fft_real_y[s + 1]; fft_imag_y[s] = fft_imag_y[s + 1];
                fft_real_z[s] = fft_real_z[s + 1]; fft_imag_z[s] = fft_imag_z[s + 1];
            }
            // Insert newest metrics directly into the final array index slots
            fft_real_x[FFT_SIZE - 1] = raw_fx - dc_offset_x; fft_imag_x[FFT_SIZE - 1] = 0.0;
            fft_real_y[FFT_SIZE - 1] = raw_fy - dc_offset_y; fft_imag_y[FFT_SIZE - 1] = 0.0;
            fft_real_z[FFT_SIZE - 1] = raw_fz - dc_offset_z; fft_imag_z[FFT_SIZE - 1] = 0.0;

            // --- VIEW MODE A: STANDARD 1KHZ TIME DOMAIN TRACE ---
            if (current_view == VIEW_OSCILLOSCOPE) {
                int scaled_x = GRAPH_Y_CENTER - (sample->ax / ACCEL_SCALE_DIVISOR);
                int scaled_y = GRAPH_Y_CENTER - (sample->ay / ACCEL_SCALE_DIVISOR);
                int scaled_z = GRAPH_Y_CENTER - (sample->az / ACCEL_SCALE_DIVISOR);

                if (scaled_x < GRAPH_Y_MIN_BOUND)  scaled_x = GRAPH_Y_MIN_BOUND;
                if (scaled_x >= GRAPH_Y_MAX_BOUND) scaled_x = GRAPH_Y_MAX_BOUND - 1;
                if (scaled_y < GRAPH_Y_MIN_BOUND)  scaled_y = GRAPH_Y_MIN_BOUND;
                if (scaled_y >= GRAPH_Y_MAX_BOUND) scaled_y = GRAPH_Y_MAX_BOUND - 1;
                if (scaled_z < GRAPH_Y_MIN_BOUND)  scaled_z = GRAPH_Y_MIN_BOUND;
                if (scaled_z >= GRAPH_Y_MAX_BOUND) scaled_z = GRAPH_Y_MAX_BOUND - 1;

                int clear_ahead = (current_x + 2) % SCREEN_WIDTH;
                uint8_t blank_stripe[(GRAPH_Y_MAX_BOUND - GRAPH_Y_MIN_BOUND) * 2] = {0};
                lcd_set_window(clear_ahead, GRAPH_Y_MIN_BOUND, clear_ahead, GRAPH_Y_MAX_BOUND - 1);
                lcd_send_data(blank_stripe, sizeof(blank_stripe));
                draw_grid_line_patch(clear_ahead, DARK_GREY);

                if (current_x > 0) {
                    lcd_draw_line(last_x, prev_y_x[last_x], current_x, scaled_x, 0x07E0); // Green X
                    lcd_draw_line(last_x, prev_y_y[last_x], current_x, scaled_y, 0x07FF); // Cyan Y
                    lcd_draw_line(last_x, prev_y_z[last_x], current_x, scaled_z, 0xF800); // Red Z
                }

                prev_y_x[current_x] = scaled_x;
                prev_y_y[current_x] = scaled_y;
                prev_y_z[current_x] = scaled_z;

                last_x = current_x;
                current_x++;
                if (current_x >= SCREEN_WIDTH) { current_x = 0; last_x = SCREEN_WIDTH - 1; }
            }

            // --- View Mode B: FFT Frequency Spectrum Display ---
            // Stride of 16 samples optimizes SPI/FFT workload while maintaining ~60Hz refresh
            stride_counter++;
            if (stride_counter >= 16) {
                stride_counter = 0;

                if (current_view == VIEW_FFT_SPECTRUM) {
                    float temp_rx[FFT_SIZE], temp_ix[FFT_SIZE];
                    float temp_ry[FFT_SIZE], temp_iy[FFT_SIZE];
                    float temp_rz[FFT_SIZE], temp_iz[FFT_SIZE];
                    memcpy(temp_rx, fft_real_x, sizeof(temp_rx)); memcpy(temp_ix, fft_imag_x, sizeof(temp_ix));
                    memcpy(temp_ry, fft_real_y, sizeof(temp_ry)); memcpy(temp_iy, fft_imag_y, sizeof(temp_iy));
                    memcpy(temp_rz, fft_real_z, sizeof(temp_rz)); memcpy(temp_iz, fft_imag_z, sizeof(temp_iz));

                    compute_fft(temp_rx, temp_ix, FFT_SIZE);
                    compute_fft(temp_ry, temp_iy, FFT_SIZE);
                    compute_fft(temp_rz, temp_iz, FFT_SIZE);

                    int column_spacing = 18; 
                    float max_magnitude = 0.0;
                    int peak_bin_index = 0;

                    for (int i = 1; i < FFT_SIZE / 2; i++) {
                        float mag_x = sqrt(temp_rx[i]*temp_rx[i] + temp_ix[i]*temp_ix[i]);
                        float mag_y = sqrt(temp_ry[i]*temp_ry[i] + temp_iy[i]*temp_iy[i]);
                        float mag_z = sqrt(temp_rz[i]*temp_rz[i] + temp_iz[i]*temp_iz[i]);

                        if (mag_x > max_magnitude) { max_magnitude = mag_x; peak_bin_index = i; }
                        if (mag_y > max_magnitude) { max_magnitude = mag_y; peak_bin_index = i; }
                        if (mag_z > max_magnitude) { max_magnitude = mag_z; peak_bin_index = i; }

                        int height_x = (int)(mag_x * 140); if (height_x > 180) height_x = 180;
                        int height_y = (int)(mag_y * 140); if (height_y > 180) height_y = 180;
                        int height_z = (int)(mag_z * 140); if (height_z > 180) height_z = 180;

                        int start_x_pos = 15 + ((i - 1) * column_spacing);

                        // Calculate the new target Y coordinates for the peak dots
                        int target_x_y = GRAPH_Y_MAX_BOUND - height_x;
                        int target_y_y = GRAPH_Y_MAX_BOUND - height_y;
                        int target_z_y = GRAPH_Y_MAX_BOUND - height_z;

                        // 1. FAST ERASE: Erase ONLY the specific single dots drawn in the previous frame
                        lcd_draw_pixel(start_x_pos,     prev_peak_x_y[i], 0x0000);
                        lcd_draw_pixel(start_x_pos + 4, prev_peak_y_y[i], 0x0000);
                        lcd_draw_pixel(start_x_pos + 8, prev_peak_z_y[i], 0x0000);

                        // 2. FAST PLOT: Draw the fresh, isolated single peak dots
                        lcd_draw_pixel(start_x_pos,     target_x_y, 0x07E0); // Green X Dot
                        lcd_draw_pixel(start_x_pos + 4, target_y_y, 0x07FF); // Cyan Y Dot
                        lcd_draw_pixel(start_x_pos + 8, target_z_y, 0xF800); // Red Z Dot

                        // 3. Cache the current dot position coordinates into history arrays
                        prev_peak_x_y[i] = target_x_y;
                        prev_peak_y_y[i] = target_y_y;
                        prev_peak_z_y[i] = target_z_y;
                    }

                    float peak_frequency = peak_bin_index * (1000.0 / 32.0);
                    if (max_magnitude < 0.15) peak_frequency = 0.0;

                    char peak_string_buffer[16];
                    snprintf(peak_string_buffer, sizeof(peak_string_buffer), "Peak:%-5.1fHz", peak_frequency);
                    lcd_print(180, 10, peak_string_buffer, 0xFFE0);
                    
                    vTaskDelay(1); // Short breath to keep OS watchdogs fed
                    points_drawn = 0;
                }
            }


            vRingbufferReturnItem(imu_ring_buffer, (void *)sample);

            points_drawn++;
            if (points_drawn >= 16) { points_drawn = 0; vTaskDelay(1); }
        } else {
            vTaskDelay(1);
            points_drawn = 0;
        }
    }
}


/**
 * @brief Radix-2 In-place Cooley-Tukey FFT algorithm
 *        Processes data blocks to output individual amplitude values
 */
void compute_fft(float *real, float *imag, int n) {
    // 1. Bit-reversal permutation step
    int j = 0;
    for (int i = 0; i < n; i++) {
        if (i < j) {
            float temp = real[i]; real[i] = real[j]; real[j] = temp;
            temp = imag[i]; imag[i] = imag[j]; imag[j] = temp;
        }
        int m = n >> 1;
        while (m >= 2 && j >= m) { j -= m; m >>= 1; }
        j += m;
    }

    // 2. Danielson-Lanczos loop execution stages
    for (int len = 2; len <= n; len <<= 1) {
        float ang = 2.0 * M_PI / len;
        float wlen_r = cos(ang);
        float wlen_i = -sin(ang); // Minus for forward transform
        for (int i = 0; i < n; i += len) {
            float w_r = 1.0;
            float w_i = 0.0;
            for (int k = 0; k < len / 2; k++) {
                int u_idx = i + k;
                int v_idx = i + k + len / 2;
                float t_r = w_r * real[v_idx] - w_i * imag[v_idx];
                float t_i = w_r * imag[v_idx] + w_i * real[v_idx];
                real[v_idx] = real[u_idx] - t_r;
                imag[v_idx] = imag[u_idx] - t_i;
                real[u_idx] += t_r;
                imag[u_idx] += t_i;
                float next_w_r = w_r * wlen_r - w_i * wlen_i;
                w_i = w_r * wlen_i + w_i * wlen_r;
                w_r = next_w_r;
            }
        }
    }
}



/**
 * @brief Register touch controller chip to the master SPI hardware bus
 */
void init_xpt2046_touch(void) {
    gpio_reset_pin(PIN_NUM_TOUCH_IRQ);
    gpio_set_direction(PIN_NUM_TOUCH_IRQ, GPIO_MODE_INPUT);

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2000000,           // 2 MHz touch clock speed
        .mode = 0,                            // SPI Mode 0
        .spics_io_num = PIN_NUM_TOUCH_CS,
        .queue_size = 3,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &devcfg, &spi_touch_handle));
    ESP_LOGI(TAG, "Touch controller registered on GPIO %d.", PIN_NUM_TOUCH_CS);
}

/**
 * @brief Polling routine checking if a physical finger press event is occurring
 *        Transmits a dummy command byte to flush the XPT2046 register state
 *        Returns true if screen is being touched
 */
bool is_screen_touched(void) {
    // 1. Raw check: Pin 36 drops low when touched
    if (gpio_get_level(PIN_NUM_TOUCH_IRQ) == 0) {
        
        // 2. Transmit a standard Power-Down / Clear command byte (0x80) to the XPT2046.
        // This is crucial to instruct the touch chip to release the IRQ wire after reading!
        uint8_t touch_clear_cmd = 0x80;
        spi_transaction_t t = {
            .length = 8,
            .tx_buffer = &touch_clear_cmd,
        };
        
        // Execute transmission safely over the touch handle channel
        spi_device_polling_transmit(spi_touch_handle, &t);
        
        // Brief debounce buffer to allow line stabilization
        vTaskDelay(pdMS_TO_TICKS(10));
        
        // 3. Confirm pin is still low to filter out signal noise spikes
        if (gpio_get_level(PIN_NUM_TOUCH_IRQ) == 0) {
            return true;
        }
    }
    return false;
}



void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(500));
    
    init_ili9341_screen();
    init_xpt2046_touch();
    init_i2c_mpu6050();

    imu_ring_buffer = xRingbufferCreate(4096, RINGBUF_TYPE_NOSPLIT);
    if (imu_ring_buffer == NULL) return;

    xTaskCreate(imu_1khz_sampling_task, "imu_sampling_task", 3072, NULL, 10, NULL);
    xTaskCreate(spi_display_rendering_task, "spi_render_task", 5120, NULL, 1, NULL); // Boosted stack allocation slightly for local math arrays
}


