# Custom ROS 2 Hardware Interface for Serial IMU

This document outlines the **low-level C++ driver** I developed to integrate a generic 6-axis/9-axis serial IMU into the ROS 2 Control ecosystem.

## The challenge & Solution

The challenge is try to locate a omnidirectional robot with fusion sensor. To make this possible, the orientation is a key factor. The idea is to broadcast a IMU message and then merge it with an UWB sensor trough an Extended Kalman Filter.

**Why using ROS2Control?**
*   **Zero Latency:** By bypassing the messaging layer for raw data acquisition, the Controller Manager reads sensor data directly from memory.
*   **Robustness:** The driver handles the "dirty" reality of serial communication—byte misalignment, electrical noise, and drift—before the data ever reaches the rest of the robot. 

## Technical Implementation
The core of this project is the `imu_hw_interface.cpp`, which acts as the translation layer between the raw UART bytes and the `hardware_interface` standard.

1.  **Binary Protocol Decoding:** The driver continuously parses the serial buffer looking for the `0x55` header, reassembling fragmented packets into coherent frames.
2.  **Data Integrity (Checksum):** Serial communication in robotics is prone to noise. I implemented a strict checksum verification that discards corrupted frames instantly to prevent phantom movements.
3.  **Hardware Lifecycle Management:** Instead of just reading, the driver takes control of the sensor state—forcing specific baud rates and resetting the Z-axis reference during the configuration phase. 

## Representative Code Fragments
The following snippets illustrate how I handled the specific constraints of the hardware.

### 1. Synchronous Hardware Configuration
To ensure the sensor is in a known state before operation, I implemented a command sequence that respects the device's internal processing time. This prevents the "command flooding" that often crashes embedded sensors on startup.

```cpp
// Handling hardware latency during initialization
auto send_command = [&](const LibSerial::DataBuffer &cmd, int wait_ms, int iterations = 0) {
    for (int i=0; i<iterations; i++) 
    {
      // Unlock device (Key) -> Wait -> Send Command -> Wait
      serial_port_->Write(key_);              
      serial_port_->DrainWriteBuffer();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));

      serial_port_->Write(cmd);       
      serial_port_->DrainWriteBuffer();
      // Critical: waiting for the MCU to process the command
      std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
    }
};

// Force Z-axis reset and enable specific data output
send_command(reset_z_, 100, 10);
send_command(data_output_, 100, 10);
```
