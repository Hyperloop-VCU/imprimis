
// This is the firmware for ESP32 board "A" connected to the PC.

#include <esp_now.h>
#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include "../../common/config.h"
#include <FlyskyIBUS.h>
#include <esp_wifi.h>

bool yellowLightOn = false;
unsigned long yellowLightLastSwitched = millis();
unsigned long manualCommandLastSent = millis();
unsigned long wheelTicksLastSent = millis();

std::atomic<bool> boardBConnected{};
std::atomic<bool> manualMode{};
std::atomic<float> leftAngvel{};
std::atomic<float> rightAngvel{};
std::atomic<int16_t> leftRunningCount{};
std::atomic<int16_t> rightRunningCount{};

FlyskyIBUS IBUS(Serial2, RX_RC_IBUS, TX_RC_IBUS);
esp_now_peer_info_t peerInfo;
char rosBuffer[SERIAL_BUFFER_SIZE];
int bufferIndex = 0;


// Receive data callback: runs whenever B sends wheel angvels to A
void receiveDataCB(const uint8_t * mac, const uint8_t *incomingData, int len) 
{
  boardBConnected = true; // assume we will always be able to send data if we can receive it
  // copy recieved bytes into the struct so we can access/modify the data
  struct BtoAPacket received_data;
  if (len != sizeof(BtoAPacket)) return;
  memcpy(&received_data, incomingData, sizeof(BtoAPacket));

  // update atomics
  leftAngvel = received_data.currLeftAngvel;
  rightAngvel = received_data.currRightAngvel;
  leftRunningCount += received_data.leftCount;
  rightRunningCount += received_data.rightCount;
}

// Send data callback: runs whenever A sends commands/setpoints to B
void sendDataCB(const uint8_t *mac_addr, esp_now_send_status_t status)
{
  if (status != ESP_NOW_SEND_SUCCESS) boardBConnected = false;
  else boardBConnected = true;
}

// non-blocking function
// repeatedly calling this will keep appending new characters sent by ROS to the serial buffer.
// once we see a \n, the command is done. We only send it to board B if we're autonomous, but we always send data back to ROS when the command is done.
void handleROS() 
{
  while (Serial.available() > 0) {

  char inChar = Serial.read();
    
  // message finished
  if (inChar == '\n') {

    // autonomous mode
    if (!manualMode) {
      struct AtoBPacket dataToSend{};
      dataToSend.openLoop = 0;
      dataToSend.ignorePacket = false;

      // setpoint command
      if (rosBuffer[0] == 's') {
        int valsRead = sscanf(rosBuffer, "s %f %f", &dataToSend.setLeftAngvel, &dataToSend.setRightAngvel);
        if (valsRead == 2) {
          esp_now_send(B_MAC, (uint8_t*)&dataToSend, sizeof(AtoBPacket));
        }
        else {
          // handle failed read
        }
      }

      // pid gain command
      else if (rosBuffer[0] == 'e') {
        int valsRead = sscanf(rosBuffer, "e %f %f %f %d", &dataToSend.newKp, &dataToSend.newKi, &dataToSend.newKd, &dataToSend.gainChange);
        if (valsRead == 4) {
          esp_now_send(B_MAC, (uint8_t*)&dataToSend, sizeof(AtoBPacket));
        }
        else {
          // handle failed read
        }
      }
    }

    // get data command: works in both manual and autonomous mode
    if (rosBuffer[0] == 'g') {
      float leftAngvel_tmp = leftAngvel;
      float rightAngvel_tmp = rightAngvel;
      bool boardBConnected_tmp = boardBConnected;
      bool manual_tmp = manualMode;
      Serial.printf("@%.2f %.2f %d %d %ld\n", leftAngvel_tmp, rightAngvel_tmp, manual_tmp, boardBConnected_tmp, 0); // 0 is the old rtlatency value
    }
    bufferIndex = 0;
  } 

  // message in-progress
  else if (bufferIndex < SERIAL_BUFFER_SIZE - 1) {
    rosBuffer[bufferIndex] = inChar;
    bufferIndex++;
  }

  // message still in-progress but we overflowed the buffer. this should never happen
  else {
    bufferIndex = 0;
  }

}
}

// UBX-ESF-MEAS, 2 measurements: rear-left (8), rear-right (9), relative ticks
// passing int16_t is OK for dL and dR
void send_wheel_ticks_to_f9r(HardwareSerial &port, uint32_t timeTag, int32_t leftCount, int32_t rightCount) {
  // create buffer for the message and fill in the header: sync, class, id, len=16 + checksum
  uint8_t msg[24] = {0xB5, 0x62, 0x10, 0x02, 16, 0};

  // define helpers
  auto put32 = [&](int offset, uint32_t value) { 
    for (int i = 0; i < 4; i++) 
      msg[offset + i] = value >> (8 * i); 
  };
  auto format_tick  = [](int32_t value, uint8_t type) -> uint32_t {
    uint32_t formatted = (uint32_t)abs(value) & 0x7FFFFF; // bits 0-22: magnitude
    if (value < 0) formatted |= 1UL << 23;                // bit 23: backward
    return formatted | ((uint32_t)type << 24);            // bits 24-29: data type
  };

  // populate message payload
  put32(6, timeTag);                           // timeTag (ms)
  msg[10] = 0; msg[11] = 2 << 3;               // flags: numMeas=2 (bits 11-15), no time mark
  msg[12] = 0; msg[13] = 0;                    // id
  put32(14, format_tick(leftCount, 8));        // left value
  put32(18, format_tick(rightCount, 9));       // right value
  uint8_t a = 0, b = 0;

  // compute and populate checksum
  for (int i = 2; i < 22; i++) { 
    a += msg[i]; 
    b += a; 
  }
  msg[22] = a; 
  msg[23] = b;

  // send message
  port.write(msg, sizeof(msg));
}



void setup() 
{  
  Serial.begin(SERIAL_BAUD_RATE_A); // PC connection
  IBUS.begin(); // RC receiver connection, uses serial2, baud rate is set by the driver
  Serial1.begin(F9R_BAUD_RATE_A, SERIAL_8N1, RX_F9R, TX_F9R);

  // ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(11, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_max_tx_power(84);
  esp_now_init();
  memcpy(peerInfo.peer_addr, B_MAC, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = true;
  esp_now_set_pmk((uint8_t *)PMK);
  for (uint8_t i = 0; i < 16; i++) peerInfo.lmk[i] = LMK[i];
  esp_now_add_peer(&peerInfo);
  esp_now_register_recv_cb(esp_now_recv_cb_t(receiveDataCB));
  esp_now_register_send_cb(esp_now_send_cb_t(sendDataCB));

  // Status lights
  pinMode(GREEN_LIGHT, OUTPUT);
  pinMode(YELLOW_LIGHT, OUTPUT);
  yellowLightLastSwitched = millis();
}


void loop() 
{
  // read from RC receiver
  // these lines MUST run every iteration of the loop; if they don't, the board sends data to ROS at irregular rates. 
  // I have no idea why.
  manualMode = IBUS.getChannel(4) != 2000;
  float manualXInput = (IBUS.getChannel(0) - 1500.0) / 500.0;
  float manualYInput = (IBUS.getChannel(1) - 1500.0) / 500.0;

  // status lights
  if (manualMode) {
    digitalWrite(YELLOW_LIGHT, HIGH);
    yellowLightOn = true;
  }
  else if ((millis() - yellowLightLastSwitched) > YELLOW_SWITCH_PERIOD_MS) {
    yellowLightOn = !yellowLightOn;
    digitalWrite(YELLOW_LIGHT, (yellowLightOn ? HIGH : LOW));
    yellowLightLastSwitched = millis();
  }
  digitalWrite(GREEN_LIGHT, (boardBConnected ? HIGH : LOW));

  // serial parsing and autonomous control
  handleROS();

  // manual control
  if (manualMode && (millis() - manualCommandLastSent > MANUAL_CONTROL_PERIOD_MS)) {
    struct AtoBPacket dataToSend{};
    dataToSend.openLoop = 1;
    dataToSend.setLeftAngvel = manualYInput + manualXInput;
    dataToSend.setRightAngvel = manualYInput - manualXInput;
    esp_now_send(B_MAC, (uint8_t*)&dataToSend, sizeof(AtoBPacket));
    manualCommandLastSent = millis();
  }

  // send wheel ticks to f9r. If board B doesn't send anything, they'll be zero
  if (millis() - wheelTicksLastSent > WHEEL_TICK_SEND_PERIOD_MS) {
    int16_t ltmp = leftRunningCount; // implicit casting is OK
    int16_t rtmp = rightRunningCount;
    send_wheel_ticks_to_f9r(Serial1, millis(), ltmp, rtmp);
    wheelTicksLastSent = millis();
    //Serial.printf("%+05d %+05d %d\n", ltmp, rtmp, millis() - wheelTicksLastSent);
    leftRunningCount = 0;
    rightRunningCount = 0;
  }

}