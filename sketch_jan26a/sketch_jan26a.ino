#include <Encoder.h>
#include <ModbusRTUSlave.h>

// ---------------- Relay pins ----------------
// Keeping the same relay intent as your uploaded sketch
// STOP = all off
// FWR/REV driven by RLP3/RLP4
#define RLP1  6
#define RLP2  7
#define RLP3  4
#define RLP4  5

// ---------------- Encoder pins ----------------
// Use the two external interrupt pins on UNO/Nano
#define ENC_A 2
#define ENC_B 3

// ---------------- Modbus ----------------
static const uint8_t SLAVE_ID = 1;
static const unsigned long MODBUS_BAUD = 115200;

// Holding registers
// 0 = command: 0 stop, 1 fwr, 2 rev
// 1 = zero encoder request: write 1 to zero, auto-clears to 0
uint16_t holdingRegisters[2] = {0, 0};

// Input registers
// 0 = dirState
// 1 = encoder count low word
// 2 = encoder count high word
uint16_t inputRegisters[3] = {0, 0, 0};

ModbusRTUSlave modbus(Serial);
Encoder linearEncoder(ENC_A, ENC_B);

// ---------------- Command / State ----------------
enum DirState : uint16_t { DIR_STOP = 0, DIR_FWR = 1, DIR_REV = 2 };
DirState dirState = DIR_STOP;

// ---------------- Helpers ----------------
void setRelays(bool on) {
  digitalWrite(RLP1, on ? HIGH : LOW);
  digitalWrite(RLP2, on ? HIGH : LOW);
  digitalWrite(RLP3, on ? HIGH : LOW);
  digitalWrite(RLP4, on ? HIGH : LOW);
}

void applyDirection(DirState s) {
  dirState = s;

  switch (s) {
    case DIR_STOP:
      setRelays(false);
      break;

    case DIR_FWR:
      // Match your current sketch behavior
      digitalWrite(RLP1, LOW);
      digitalWrite(RLP2, LOW);
      digitalWrite(RLP3, HIGH);
      digitalWrite(RLP4, LOW);
      break;

    case DIR_REV:
      // Match your current sketch behavior
      digitalWrite(RLP1, LOW);
      digitalWrite(RLP2, LOW);
      digitalWrite(RLP3, LOW);
      digitalWrite(RLP4, HIGH);
      break;
  }
}

void updateInputRegisters() {
  long count = linearEncoder.read();

  inputRegisters[0] = (uint16_t)dirState;
  inputRegisters[1] = (uint16_t)(count & 0xFFFF);
  inputRegisters[2] = (uint16_t)((count >> 16) & 0xFFFF);
}

void processHoldingRegisters() {
  // command register
  switch (holdingRegisters[0]) {
    case 0:
      applyDirection(DIR_STOP);
      break;
    case 1:
      applyDirection(DIR_FWR);
      break;
    case 2:
      applyDirection(DIR_REV);
      break;
    default:
      applyDirection(DIR_STOP);
      holdingRegisters[0] = 0;
      break;
  }

  // zero request
  if (holdingRegisters[1] != 0) {
    linearEncoder.write(0);
    holdingRegisters[1] = 0;  // auto-clear ack
  }
}

void setup() {
  pinMode(RLP1, OUTPUT);
  pinMode(RLP2, OUTPUT);
  pinMode(RLP3, OUTPUT);
  pinMode(RLP4, OUTPUT);

  applyDirection(DIR_STOP);

  Serial.begin(MODBUS_BAUD);

  modbus.configureHoldingRegisters(holdingRegisters, 2);
  modbus.configureInputRegisters(inputRegisters, 3);
  modbus.begin(SLAVE_ID, MODBUS_BAUD, SERIAL_8N1);
}

void loop() {
  modbus.poll();
  processHoldingRegisters();
  updateInputRegisters();
}



////check if encoder work
// #include <Encoder.h>

// #define ENC_A 2
// #define ENC_B 3

// Encoder myEnc(ENC_A, ENC_B);

// long lastCount = 0;

// void setup() {
//   Serial.begin(115200);

//   pinMode(ENC_A, INPUT_PULLUP);
//   pinMode(ENC_B, INPUT_PULLUP);

//   Serial.println("Encoder Test Started");
// }

// void loop() {
//   long newCount = myEnc.read();

//   if (newCount != lastCount) {
//     Serial.print("Count: ");
//     Serial.println(newCount);
//     lastCount = newCount;
//   }
// }




/////check if the Modbus work
// #include <ModbusRTUSlave.h>

// // ---------------- Modbus settings ----------------
// static const uint8_t SLAVE_ID = 1;
// static const unsigned long BAUD = 115200;

// // Input registers:
// // 0 = heartbeat (16-bit, increments every second)
// // 1 = counter low word
// // 2 = counter high word
// uint16_t inputRegisters[3] = {0, 0, 0};

// ModbusRTUSlave modbus(Serial);

// // 32-bit counter
// uint32_t counter32 = 0;
// unsigned long lastUpdateMs = 0;

// void updateRegisters() {
//   inputRegisters[0] = (uint16_t)(counter32 & 0xFFFF);       // simple heartbeat too
//   inputRegisters[1] = (uint16_t)(counter32 & 0xFFFF);       // low word
//   inputRegisters[2] = (uint16_t)((counter32 >> 16) & 0xFFFF); // high word
// }

// void setup() {
//   Serial.begin(BAUD);

//   modbus.configureInputRegisters(inputRegisters, 3);
//   modbus.begin(SLAVE_ID, BAUD, SERIAL_8N1);

//   updateRegisters();
// }

// void loop() {
//   modbus.poll();

//   unsigned long now = millis();
//   if (now - lastUpdateMs >= 100) {
//     lastUpdateMs = now;
//     counter32++;
//     updateRegisters();
//   }
// }



 