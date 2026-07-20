| Supported Targets | ESP32 |
| ----------------- | ----- |

# MPU6050 FFT Display

This project demonstrates real-time 3-axis accelerometer data acquisition from an MPU6050 sensor with dual-mode visualization on an ILI9341 TFT display:

* **Oscilloscope Mode**: Real-time waveform plot of X, Y, Z acceleration channels at 1 kHz sampling rate
* **FFT Spectrum Mode**: Frequency domain analysis with peak detection for vibration analysis

The application features a touch-responsive display for mode switching and is optimized for the Cheap Yellow Display (CYD) development board.


![Logo](images/648113e4-0686-41d0-bbb1-bba4ec27b9fc.jpeg)



## Hardware Required

* **ESP32 Cheap Yellow Display (CYD)** development board
* **MPU6050** 3-axis accelerometer/gyroscope (connected via I2C)
* **ILI9341** TFT display controller (SPI interface)
* **XPT2046** touch controller (SPI interface)
* USB-C cable for power and programming

### Pinout Configuration

| Component | Pin | ESP32 GPIO |
| --------- | --- | ---------- |
| MPU6050 SDA | SDA | GPIO27 |
| MPU6050 SCL | SCL | GPIO22 |
| ILI9341 MOSI | MOSI | GPIO13 |
| ILI9341 CLK | CLK | GPIO14 |
| ILI9341 CS | CS | GPIO15 |
| ILI9341 DC | DC | GPIO2 |
| ILI9341 BCKL | BACKLIGHT | GPIO21 |
| XPT2046 CS | CS | GPIO33 |
| XPT2046 IRQ | IRQ | GPIO36 |

## How to Build and Run

Ensure ESP-IDF is properly installed and configured:

```bash
cd MPU60506_display_draw_faster_fft_github
idf.py set-target esp32
```

### Build, Flash and Monitor

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Replace `/dev/ttyUSB0` with your actual serial port. To exit the monitor, press `Ctrl+]`.

## Features

### Real-Time Oscilloscope Mode
- **1 kHz Sampling Rate**: Hardware-synchronized I2C acquisition from MPU6050
- **Multi-Channel Display**: Simultaneous X (green), Y (cyan), Z (red) acceleration traces
- **Auto-Scaling**: Dynamic range adjustment with DC offset removal
- **Grid Reference**: Visual reference markers for amplitude measurement

### FFT Spectrum Analysis Mode
- **32-Point FFT**: Cooley-Tukey algorithm optimized for ESP32
- **Frequency Resolution**: ~31 Hz bins (1 kHz / 32)
- **Peak Detection**: Automatic identification of dominant frequency
- **Refresh Rate**: ~60 Hz for smooth spectrum updates

### Touch Interface
- **Mode Switching**: Single-tap screen to toggle between Oscilloscope and FFT modes
- **Debounced Input**: Stable touch detection via XPT2046 controller
- **Visual Feedback**: On-screen mode indicators

## Example Output

```text
I (500) MPU6050_CYD_PLOT: CYD Screen memory successfully re-mapped to Landscape.
I (520) MPU6050_CYD_PLOT: MPU6050 hard-configured to a true 1kHz sampling rate.
I (540) MPU6050_CYD_PLOT: Touch controller registered on GPIO 33.
```

The display will show real-time acceleration traces. Touch the screen to switch between oscilloscope and FFT spectrum modes.

## Troubleshooting

### Display Not Showing
- Verify SPI and I2C pin connections match the pinout configuration
- Ensure backlight GPIO (GPIO21) is properly connected and voltage is 3.3V
- Check ILI9341 initialization in `mpu6050_display.c`

### No Sensor Data
- Confirm MPU6050 I2C address is 0x68
- Verify SCL/SDA pull-up resistors (typically 4.7kΩ)
- Check I2C clock speed is set to 400kHz

### Touch Not Responding
- Verify XPT2046 CS and IRQ pins are correctly connected
- Check that touch interrupt (GPIO36) reads low when screen is touched
- Ensure SPI clock for touch is ≤2 MHz

### Build Errors
- Run `idf.py fullclean` to clear old build artifacts
- Verify ESP-IDF version compatibility
- Check that all required components are installed

For additional support, refer to the [ESP-IDF Documentation](https://docs.espressif.com/projects/esp-idf/en/latest/).
