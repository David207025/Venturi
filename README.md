# High-Speed Robotics Control & Sensor Fusion Platform

A custom-made line follower robot with the goal of achieving high speeds while maintaining accuracy of movement. Everything in this project was self-made, from the gearboxes to the PCBs, including mechanical aspects of the connections and part mounting.

---

## Project Overview

Line follower robots usually make use of well-known consumer electronics. Venturi uses high efficiency ICs, allowing the microcontroller (ESP32-P4-WIFI6) to quickly and precisely measure the data to control the direction of the robot.  

### Key Engineering Goals
* **High-Speed Analog Acquisition:** Integrate an **ADS7961** 16-channel ADC on a dedicated SPI bus to sample several external infrared distance sensors (QRE1113) used for line sensing.
    * To do so, the sensors rely on the IR absorption differences between light and black surfaces

* **Precision Movement Measurement:** Through the **ICM-42688-P** connected to a secondary SPI bus, the microcontroller within the system can measure both the position of the line and the current acceleration of the vehicle, with an expected rate of 20,000 update cycles per second, consisting of data acquisition from all 22 sensing units (16 IR-Phototransistors, 3 gyroscope axes and 3 accelerometer axes)

* **Custom Power Architecture:** The microcontroller will be powered over the **AP64500** synchronous buck regulator by stepping down a 2S LiPo battery (`7.4 V – 8.4 V`) to a regulated `5.0 V` system rail while preserving isolated USB-C programming.
* **Design for accurate sensor measurements:** The IR-LEDs are powered using an external LDO (MIC29152), ensuring a constant illumination of the track.

### Task assignment of team members:

1. David Vacaroiu: Hardware and mechanical design. Creates the full physical robot.
2. Valerie Niederreiter: Programs the MCU, from the peripheral protocols down to the control loop.

---

## System Architecture

### 1. Microcontroller & Compute
Built around the **ESP32-P4-WIFI6** module, utilizing flexible GPIO matrix routing for dual independent SPI buses (`IMU` and `ADC`) and user interface switches.

### 2. Sensor & Acquisition Subsystem
As mentioned above, both sensing units are connected over split SPI lanes, allowing the ESP32 parallel communication at speeds of up to 20 MHz using direct memory access.

### 3. Power Supply (`AP64500` Buck Stage)
* **Input:** 2S LiPo battery (`7.4 V` nominal, `8.4 V` max).
* **Output:** Regulated **`5.0 V` (`VSYS`)**

---

## Repository Structure

**Documentation:** A work-in-progress documentation in the format of an HTBLuVA Diplomarbeit (Austrian technical high school senior thesis)

**ESP32_ESC_BLDC_Test:** An Arduino sketch created to control the ESC modules with a BLHeli_S firmware using different protocols, from Multishot to DShot300

## Important note:
Current commit does not contain any final software, as the project is currently in the hardware development phase.

---

## PCB Documentation

For detailed PCB documentation (Schematic, Layout, part placement, etc.) see the [technical documentation](technical_documentation_EN.pdf).