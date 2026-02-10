# Custom ROS 2 Hardware Interface for Serial IMU

This document outlines the **low-level C++ driver** I developed to integrate a generic 6-axis/9-axis serial IMU into the ROS 2 Control ecosystem.

## The challenge & Solution

The challenge is try to locate a omnidirectional robot with fusion sensor. To make this possible, the orientation is a key factor. The idea is to broadcast a IMU message and then merge it with an UWB sensor trough an Extended Kalman Filter.

**Why using ROS2Control?**
*   **Zero Latency:** By bypassing the messaging layer for raw data acquisition, the Controller Manager reads sensor data directly from memory.
*   **Robustness:** The driver handles the "dirty" reality of serial communication—byte misalignment, electrical noise, and drift—before the data ever reaches the rest of the robot. 

## Technical Implementation
The core of this project is the `imu_hw_interface.cpp`, which recieves the IMU raw UART bytes and sends it as a `states_interface` through the `hardware_interface` standard.

1.  **Binary Protocol Decoding:** The driver continuously reads the serial buffer looking for the `0x55` ID, arranging the frames following the comunication protocol specifications.
2.  **Data Integrity (Checksum):** To fight the noise in the Serial comunication, we have to check if the message is correct, so is important to have redoundancy factor, like a Checksum.
3.  **Hardware Lifecycle Management:** Instead of just reading, the driver takes control of the sensor state—forcing specific baud rates and resetting the Z-axis reference during the configuration phase. 

## Code Fragments
The following snippets show highlighted code fragments to show my solution to the challenge.
### 1. Custom function to send commands
As the writing specific process is quite tedious, I made a function wich follows the comunication protocol to ensure the data is sent correctly
```cpp
auto send_command = [&](const LibSerial::DataBuffer &cmd, int wait_ms, int iterations = 0) {
    for (int i=0; i<iterations; i++) {
        serial_port_->Write(key_);              
        serial_port_->DrainWriteBuffer();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
        serial_port_->Write(cmd);       
        serial_port_->DrainWriteBuffer();
        std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
    }
};
```

### 2. Configuration
In the `on_configure` section, I make sure the serial comunication is set correctly. Then, using de custom `send_command()` function, I reset the z axis and set the diferent types of data outputs I want: acceleration, velocity, angle and magnetometer.
* **imu_hw_interface.hpp**
```hpp
//private variables
std::string port_name_;
int baud_rate_;
std::shared_ptr<LibSerial::SerialPort> serial_port_;
        
size_t buffer_size_; //11*num_sortides

uint8_t header1 = 0xFF;
uint8_t header2 = 0xAA;
        
uint8_t axis_num_ = 0x01; //0x01 6-axis 0x00 9-axis
uint16_t data_output_num_ = 0b11110;//acc,gyro,angle,mag//0b01000000110;//acc, gyro, quater

LibSerial::DataBuffer key_ =       {header1, header2, 0x69, 0x88, 0xB5}; 
LibSerial::DataBuffer save_ =      {header1, header2, 0x00, 0x00, 0x00}; 
LibSerial::DataBuffer axis_config_ ={header1, header2, 0x24, axis_num_, 0x00}; //6-axis
LibSerial::DataBuffer calib_ =     {header1, header2, 0x01, 0x01, 0x00}; //auto-calibration
LibSerial::DataBuffer reset_z_ =   {header1, header2, 0x01, 0x04, 0x00}; //reset-z
LibSerial::DataBuffer data_output_ =    {header1, 
                                        header2, 
                                        0x02, 
                                        (uint8_t)(data_output_num_&0xFF),
                                        (uint8_t)(data_output_num_&0xFF00)}; //reset-z
```
* **imu_hw_interface.cpp**
```cpp
  hardware_interface::CallbackReturn Imu::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
  {
    try{
      serial_port_ = std::make_shared<LibSerial::SerialPort>();
      serial_port_->Open(port_name_);

      if (baud_rate_ == 9600)
        serial_port_->SetBaudRate(LibSerial::BaudRate::BAUD_9600);
      else if (baud_rate_ == 115200)
        serial_port_->SetBaudRate(LibSerial::BaudRate::BAUD_115200);
      else
        serial_port_->SetBaudRate(LibSerial::BaudRate::BAUD_9600);

      serial_port_->SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8); // 0xXX
      serial_port_->SetStopBits(LibSerial::StopBits::STOP_BITS_1);
      serial_port_->SetParity(LibSerial::Parity::PARITY_NONE);
      
      buffer_size_ = std::__popcount(data_output_num_)*11;
      send_command(reset_z_, 100, 10);

      send_command(save_, 200, 10);

      send_command(data_output_, 100, 10);

      send_command(save_, 200, 10);

      }
    }
```
### 3. Checksum validation
Is necessary to check if the message is correct, so we do the checksuym compparision
```cpp
// data validation
for (int i = 0; i < (int)buffer_size_/11; i++){
    uint8_t calculated_sum = 0;
    int offset = i * 11;

    // sum the payload bytes
    for (int j = 0; j < 10; j++){
        calculated_sum += buffer[offset + j];
    }

    // compare with the checksum 
    if (calculated_sum != buffer[offset + 10]){
        return hardware_interface::return_type::OK;
    }
}
```

### 4. Bit reconstruction and conversion
As I said, before, the messages are coded so, following the especifications of the protocol, it is necessary to recontruct the messages. `ROS2Control IMU` orientation works in quaternions, so I used `tf2` libraries to do the conversion. 
```cpp
// reconstruction of the 2 bytes message from binary stream
short ax = ((short)(buffer[3] << 8) | buffer[2]);
short az = ((short)(buffer[7] << 8) | buffer[6]);

// Formula: Value / Range * Scale * Gravity
double Ax = ax / 32768.0 * 16.0 * 9.807;
double Az = az / 32768.0 * 16.0 * 9.807;

// Converting Euler angles to Quaternions (ROS 2 standard)
tf2::Quaternion q;
q.setRPY(Roll, Pitch, Yaw);
```
### 5. Send data as `state_interface`
Following the `ROS2_control` standard, we must upload the reconstructed data as an IMU state interface. IMU messages requires, at least: Orientation (quaternion), angular velocity (rad/s) and acceleration (m/s²)
```cpp
  std::vector<hardware_interface::StateInterface> Imu::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    // ori (Quaternion)
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "orientation.x", &sensor_raw_data_[0]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "orientation.y", &sensor_raw_data_[1]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "orientation.z", &sensor_raw_data_[2]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "orientation.w", &sensor_raw_data_[3]));

    // angular vel
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "angular_velocity.x", &sensor_raw_data_[4]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "angular_velocity.y", &sensor_raw_data_[5]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "angular_velocity.z", &sensor_raw_data_[6]));

    // accel
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "linear_acceleration.x", &sensor_raw_data_[7]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "linear_acceleration.y", &sensor_raw_data_[8]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.sensors[0].name, "linear_acceleration.z", &sensor_raw_data_[9]));

    return state_interfaces;
  }
}
```
## Aditional features
The package also contains a `controllers.yaml` with experimental covariances, for a future EKF implementation

## Disclaimer
This package is made exclsively for the UVic-UCC robotics team "Garrins Metàl·lics", so it is confidential. In case you want to take a look to the complete code, contact the organization directly [**Garrins Metàl·lics**](https://github.com/Garrins-Metal-lics).
