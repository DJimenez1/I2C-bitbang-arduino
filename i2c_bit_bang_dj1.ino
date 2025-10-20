// David Jimenez
// I2C Bitbang Project

#include <arduino.h>

const uint8_t PIN_SDA = 2;
const uint8_t PIN_SCL = 3;

bool toggling = true;

const uint8_t PCF_ADDR = 0x20;	// Address of PCF
const uint8_t PCF_ADDR_w = PCF_ADDR << 1;
const uint8_t PCF_ADDR_r = (PCF_ADDR << 1) + 1;

uint8_t status;	// Status byte to manage input states via reference
uint8_t buffer;
uint8_t led_state = 0b1111;	// Initial LED state is off

/* 	Open drain + I2C shouldn't drive high otherwise it would short to ground,
	cause undefined logic with voltage settling, and damage pins.
	Input mode floats, so ext res drives line to Vcc (high)	*/
void SDA_release(){
  pinMode(PIN_SDA, INPUT);
}

void SDA_low(){	// drain line to ground (low)
  digitalWrite(PIN_SDA, LOW); // Set output latch to 0 before mode swap
  pinMode(PIN_SDA, OUTPUT);
}

void SCL_release(){
  pinMode(PIN_SCL, INPUT);
}

void SCL_low(){
  digitalWrite(PIN_SCL, LOW); // Set output latch to 0 before mode swap
  pinMode(PIN_SCL, OUTPUT);
}

void i2cDelay(){
  delayMicroseconds(5);
}

bool waitClockStretch(uint16_t timeout){ // Slave may hold clock down to finish logic
  unsigned int t0 = micros();
  while(digitalRead(PIN_SCL) == LOW){
    if((micros() - t0) > timeout){
      Serial.println("Error: Clock stretch timeout."); // If slave holds clock down longer than timeout, return error
      return false;
    }
  }
  return true;
}

int i2cReadBit(){
  SDA_release();
  i2cDelay();
  SCL_release(); // Only read SDA if SCL is high
  if(!waitClockStretch(1000)) return -1;
  i2cDelay();
  int b = digitalRead(PIN_SDA);
  SCL_low();
  i2cDelay();
  return b;
}

bool i2cWriteBit(uint8_t bit){
  if(bit){
    SDA_release();
  }
  else{
    SDA_low();
  }
  // Only write to SDA if SCL is low (clock ends low by default in our transaction logic)
  i2cDelay();
  SCL_release();
  if(!waitClockStretch(1000)) return false;
  i2cDelay();
  SCL_low();
  i2cDelay();
  return true;
}

bool i2cReadByte(uint8_t &byte, uint8_t ack){ // Pass byte by reference to ensure proper handling of waitClockStretch
  byte = 0;
  for(int i = 0; i<=7; i++){
    int bit = i2cReadBit();
    if(bit < 0) return false;	// Clock Stretch handler
    byte = (byte << 1) + bit;
  }
  if(!i2cWriteBit(ack)) return false; // If ack = 0 write ACK (continue polling), else write NACK (signal finished reading)
  return true;
}

bool i2cWriteByte(uint8_t byte){
  for(int b = 7; b >= 0; b--){
    if(!i2cWriteBit((byte >> b) & 1)) return false; // Bitwise and bth digit through address to write to signal on bus
       
  }
  int ack = i2cReadBit();
  return (ack == 0); // Return false if NACK (1) or ClockStretch (-1)
}

bool i2cStart(uint8_t addrByte /* 7-bit address + R/W bit */){
  // Potential guard here for sharing bus with other masters
  
  SDA_release();
  SCL_release();
  i2cDelay();
  
  SDA_low();	// Start condition SDA -> LOW then SCL -> LOW
  i2cDelay();
  SCL_low();
  i2cDelay();
  
  bool ACK = i2cWriteByte(addrByte); // Signal address of chip to start i2c
  if(!ACK){
    //Serial.print("Failed to find device at address: ");
    //Serial.println(addrByte >> 1, HEX);
    return false;
  }
  else{
    //Serial.print("Beginning communication with device at address: ");
    //Serial.println(addrByte >> 1, HEX);
    return true;
  }
}

bool i2cStop(){
  SDA_low();
  i2cDelay();
  SCL_release();
  if(!waitClockStretch(1000)) return false;
  i2cDelay();
  SDA_release();
  i2cDelay();
  return true;
}

bool pcfRead(uint8_t addrByte, uint8_t &byte){	// Wrap start, read byte, then stop into one helper
  bool ACK = i2cStart(addrByte);
  if(!ACK) return false;
  else{
    if(!i2cReadByte(byte, 1)) return false;
    else{
      i2cStop();
    }
  }
  return true;
}

bool pcfWrite(uint8_t addrByte, uint8_t byte){	//Wrap start, write byte, then stop into one helper
  if(!i2cStart(addrByte)) return false;
  else{
    if(!i2cWriteByte(byte)) return false;
    else{
      i2cStop();
    }
  }
  return true;
}

void setup(){
  Serial.begin(115200);
  pinMode(PIN_SDA, INPUT);	// Release SDA
  pinMode(PIN_SCL, INPUT);	// Release SCL
  i2cDelay();
  SCL_low();
  
  pcfWrite(PCF_ADDR_w, 0xFF);	// Set initial outputs to off
  
  pcfRead(PCF_ADDR_r, status);	// Initialize status/buffer to read address to ensure first edges are zero
  buffer = status;
}

void loop(){
  buffer = status;
  bool error = !pcfRead(PCF_ADDR_r, status);
  if(error) return;
  
  if(toggling){
    uint8_t edge_releases = (status >> 4) & ~(buffer >> 4);	// Only toggle on rising edge (button released)
    led_state ^= edge_releases;	// Toggle LED state based on button releases
    uint8_t out = 0xF0 | (led_state & 0x0F);
    Serial.println(out, HEX);
    error = !pcfWrite(PCF_ADDR_w, out);
    if(error) return;
  }
  else{
    // Simply assign bits 7-4 to bits 3-0 respectively mask ((1 << num_digits) -1) << starting bit
    uint8_t mask = ((1 << 4) - 1) << 0;
    status &= ~mask;	// Clear digits in position of mask
    status |= (status >> 4);	// Replace P3-P0 with P7-P4
    status |= 0b11110000;	// Ensure output button pins remain released to guard against active high button shorting VCC to ground
    Serial.println(status);
    error = !pcfWrite(PCF_ADDR_w, status);
    if(error) return;
  }
}