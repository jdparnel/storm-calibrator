# Storm Calibrator

A professional pressure calibration instrument built on the **Waveshare ESP32-S3 Touch LCD 7"** development board using ESP-IDF and LVGL.

## 🔧 Hardware

- **MCU**: ESP32-S3-WROOM-1-N16R8 (16MB Flash, 8MB PSRAM)
- **Display**: 7" RGB LCD Touch Screen (800×480, GT911 touch controller) 
- **Pressure Sensor**: Dwyer 616D-4 Differential Pressure Transmitter (0-20 inH2O)
- **Signal Converter**: HW-685 4-20mA to 0-3.3V Converter
- **Power**: 12V DC supply for pressure transmitter

## 📊 Features

- **Real-time Pressure Monitoring**: Reads 4-20mA signals from Dwyer 616D pressure transmitters
- **Professional Display**: 7" touchscreen interface with Storm Technologies branding
- **Accurate Calibration**: Hardware-calibrated ADC with curve fitting for precise measurements
- **Unidirectional Support**: Optimized for 0-20 inH2O differential pressure range
- **Moving Average Filtering**: Reduces noise for stable readings
- **LVGL Graphics**: Modern user interface with touch support

## 🚀 Quick Start

### Prerequisites

- **ESP-IDF v5.5.1** or later
- **Visual Studio Code** with Espressif IDF extension
- **USB-C cable** for programming
- **12V power supply** for pressure transmitter

### Hardware Setup

1. **Connect Pressure Transmitter**:
   - Dwyer 616D: 12V DC power supply
   - 4-20mA output → HW-685 converter input
   - HW-685 output → ESP32 GPIO6 (ADC1_CH5)

2. **ADC Input Configuration**:
   - GPIO6 configured for 0-3.3V range (ADC_ATTEN_DB_12)
   - 12-bit resolution (0-4095 counts)
   - Hardware calibration enabled

### Software Installation

1. **Clone Repository**:
   ```bash
   git clone https://github.com/yourusername/storm-calibrator.git
   cd storm-calibrator
   ```

2. **Set up ESP-IDF Environment**:
   ```bash
   get_idf
   idf.py set-target esp32s3
   ```

3. **Build and Flash**:
   ```bash
   idf.py build
   idf.py flash monitor
   ```

## 🔌 GPIO Pin Configuration

### ADC Input
- **GPIO6** (ADC1_CH5): Pressure sensor input (0-3.3V)

### RGB LCD Interface (7" Display)
- **VSYNC**: GPIO3, **HSYNC**: GPIO46, **DE**: GPIO5, **PCLK**: GPIO7
- **DATA0-15**: GPIO14,38,18,17,10,39,0,45,48,47,21,1,2,42,41,40

### I2C (Touch Controller)
- **SCL**: GPIO9, **SDA**: GPIO8

## 📊 Pressure Measurement

- **Range**: 0-20 inches water column (inH2O)
- **Resolution**: 12-bit ADC (0.005 inH2O theoretical)
- **Update Rate**: 2 seconds (configurable)
- **Filtering**: 10-sample moving average
- **Accuracy**: ±0.25% (dependent on transmitter)

## 🖥️ User Interface

- **Resolution**: 800×480 pixels
- **Framework**: LVGL v8.4 graphics library
- **Features**: Storm Technologies branding, real-time pressure display, touch interface

## 🏢 Storm Technologies

Built with precision engineering for professional pressure calibration applications.

## Project Structure
```
storm_calibrator/
├── CMakeLists.txt          # Top-level CMake file
├── main/
│   ├── CMakeLists.txt      # Main component CMake file
│   └── main.c              # Main application code
├── partitions.csv          # Partition table
├── sdkconfig.defaults      # Default configuration
└── README.md               # This file
```

## Next Steps
1. Test basic functionality
2. Add LCD display driver
3. Add touch panel driver
4. Implement calibration algorithms
5. Add WiFi connectivity
6. Add data logging features