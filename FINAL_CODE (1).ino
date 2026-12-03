// STM32 Blue Pill - RFID + keypad + exit button door lock with 16x2 I2C LCD
// Relay IN -> PA8 (direct, active-high)
// LCD: SDA -> PB7, SCL -> PB6
// Keypad: R1 -> PA12, R2-R4 -> PB13-PB15, C1-C3 -> PB8-PB10
// RC522: SDA(SS) -> PA4, SCK -> PA5, MISO -> PA6, MOSI -> PA7,
//        RST -> PB0, VCC -> 3.3V
// Exit button: PB4 -> button -> common ground
// DFPlayer: RX -> 1k resistor -> PA2, TX -> PA3
// SD card files: /mp3/0001.mp3, /mp3/0002.mp3, /mp3/0003.mp3
// USB-TTL: TX -> PA10, RX -> PA9, GND -> common ground

#include <Wire.h>
#include <SPI.h>
#include <LiquidCrystal_I2C.h>
#include <DFRobotDFPlayerMini.h>

// ---------- LCD ----------
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------- DFPlayer audio ----------
Uart dfSerial(PA3, PA2);  // RX, TX
DFRobotDFPlayerMini myDFPlayer;
bool playerReady = false;

const int VOLUME = 2;   // 0 to 30

const int AUDIO_GRANTED = 1;   // 0001.mp3
const int AUDIO_SPECIAL = 2;   // 0002.mp3
const int AUDIO_DENIED  = 3;   // 0003.mp3

const String AUDIO_CODE = "2026";   // plays audio only, no unlock

// ---------- Song screen ----------
const unsigned long SONG_TIMEOUT = 300000;       // backup: 5 minutes
const unsigned long SONG_NO_PLAYER_TIME = 3000;  // if DFPlayer is not connected
const unsigned long SONG_IGNORE_TIME = 1000;     // ignore early finish messages

bool songPlaying = false;
unsigned long songStartTime = 0;

// ---------- Relay ----------
const int RELAY_PIN = PA8;
const int RELAY_ON  = HIGH;   // COM connects to NO (door open)
const int RELAY_OFF = LOW;    // COM connects to NC (door locked)

// ---------- Exit button ----------
const int BUTTON_PIN = PB4;
const unsigned long BUTTON_DEBOUNCE_TIME = 50;

int lastButtonReading = HIGH;
int buttonState = HIGH;
unsigned long buttonChangeTime = 0;

// ---------- Passcode ----------
const String PASSCODE = "0000";
const unsigned int MAX_LENGTH = 8;
const unsigned long UNLOCK_TIME = 4000;        // 4 seconds
const unsigned long ENTRY_TIMEOUT = 10000;     // clear unfinished entry after 10 s

String enteredCode = "";
unsigned long lastKeyTime = 0;

// ---------- Keypad lockout ----------
const byte MAX_ATTEMPTS = 3;
const unsigned long LOCKOUT_TIME = 30000;      // 30 seconds

byte failedAttempts = 0;
bool lockedOut = false;
unsigned long lockoutStartTime = 0;

// ---------- Allowed RFID cards ----------
const byte CARD_COUNT = 2;

const byte allowedCards[CARD_COUNT][4] = {
  {0x53, 0xA7, 0x43, 0x96},
  {0xA7, 0x94, 0x32, 0x07}
};

// ---------- RC522 pins ----------
const int RFID_SS  = PA4;
const int RFID_RST = PB0;

SPISettings rfidSPI(1000000, MSBFIRST, SPI_MODE0);

// ---------- RC522 registers ----------
const byte CommandReg    = 0x01;
const byte ComIrqReg     = 0x04;
const byte ErrorReg      = 0x06;
const byte FIFODataReg   = 0x09;
const byte FIFOLevelReg  = 0x0A;
const byte ControlReg    = 0x0C;
const byte BitFramingReg = 0x0D;
const byte CollReg       = 0x0E;
const byte ModeReg       = 0x11;
const byte TxModeReg     = 0x12;
const byte RxModeReg     = 0x13;
const byte TxControlReg  = 0x14;
const byte TxASKReg      = 0x15;
const byte ModWidthReg   = 0x24;
const byte TModeReg      = 0x2A;
const byte TPrescalerReg = 0x2B;
const byte TReloadRegH   = 0x2C;
const byte TReloadRegL   = 0x2D;
const byte VersionReg    = 0x37;

// ---------- RC522 timing ----------
const unsigned long RFID_SCAN_INTERVAL = 100;
const unsigned long RFID_CHECK_INTERVAL = 2000;

unsigned long lastRfidScan = 0;
unsigned long lastRfidCheck = 0;

// ---------- Keypad ----------
const byte ROWS = 4;
const byte COLS = 3;

const int rowPins[ROWS] = {PA12, PB13, PB14, PB15};
const int colPins[COLS] = {PB8, PB9, PB10};

const char keys[ROWS][COLS] = {
  {'1', '2', '3'},
  {'4', '5', '6'},
  {'7', '8', '9'},
  {'*', '0', '#'}
};

const unsigned long DEBOUNCE_TIME = 30;

// ---------- Setup ----------
void setup() {
  // Set the relay first so the door stays locked
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);

  Serial.begin(9600);

  // Free PB4 from JTAG (SWD stays enabled)
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  for (byte r = 0; r < ROWS; r++) {
    pinMode(rowPins[r], OUTPUT);
    digitalWrite(rowPins[r], HIGH);
  }

  for (byte c = 0; c < COLS; c++) {
    pinMode(colPins[c], INPUT_PULLUP);
  }

  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();
  delay(500);

  initLCD();
  showMessage("System Starting", "Please wait...");

  pinMode(RFID_SS, OUTPUT);
  digitalWrite(RFID_SS, HIGH);
  pinMode(RFID_RST, OUTPUT);

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);
  SPI.begin();

  initRC522();

  byte version = readRegister(VersionReg);
  Serial.print("RC522 version: 0x");
  Serial.println(version, HEX);

  if (version == 0x00 || version == 0xFF) {
    Serial.println("RC522 not detected. Check wiring.");
    showMessage("RFID Error", "Check Wiring");
    delay(2000);
  }

  setupAudio();

  Serial.println("System ready. Door LOCKED.");
  delay(1000);

  showEntryScreen();
}

// ---------- Main loop ----------
void loop() {
  // Exit button
  if (exitButtonPressed()) {
    Serial.println("Exit button pressed");
    enteredCode = "";
    unlockDoor();
    showEntryScreen();
  }

  // Keypad
  char key = getKey();

  if (key != 0) {
    lastKeyTime = millis();
    handleKey(key);
  }

  // Clear an unfinished entry if left idle
  if (enteredCode.length() > 0 && millis() - lastKeyTime >= ENTRY_TIMEOUT) {
    enteredCode = "";
    Serial.println("Entry timed out");
    showEntryScreen();
  }

  // RFID
  if (millis() - lastRfidScan >= RFID_SCAN_INTERVAL) {
    lastRfidScan = millis();

    byte uid[4];

    if (readCard(uid)) {
      handleCard(uid);
    }
  }

  // Recover the RC522 if electrical noise reset it
  if (millis() - lastRfidCheck >= RFID_CHECK_INTERVAL) {
    lastRfidCheck = millis();
    checkRC522();
  }

  // Read any messages from the DFPlayer
  checkAudio();

  // Backup in case the finish message is missed
  checkSongTimeout();

  // End the keypad lockout after 30 seconds
  checkLockout();
}

// ---------- DFPlayer setup ----------
void setupAudio() {
  dfSerial.begin(9600);
  delay(3000);

  for (int i = 1; i <= 5; i++) {
    Serial.print("DFPlayer connection attempt: ");
    Serial.println(i);

    // true = acknowledgement on, true = reset the module
    if (myDFPlayer.begin(dfSerial, true, true)) {
      playerReady = true;
      break;
    }

    delay(1500);
  }

  if (playerReady) {
    Serial.println("DFPlayer connected");
    myDFPlayer.volume(VOLUME);
    delay(500);
  } else {
    Serial.println("DFPlayer failed. Door lock will work without audio.");
  }
}

// ---------- Play a file from the mp3 folder ----------
void playAudio(int track) {
  songPlaying = false;   // any new audio replaces the song

  if (playerReady) {
    // Clear old messages before starting new audio
    while (myDFPlayer.available()) {
      checkAudio();
    }

    myDFPlayer.playMp3Folder(track);
  }
}

// ---------- DFPlayer messages ----------
void checkAudio() {
  if (playerReady && myDFPlayer.available()) {
    uint8_t type = myDFPlayer.readType();
    int value = myDFPlayer.read();

    if (type == DFPlayerError) {
      Serial.print("DFPlayer error code: ");
      Serial.println(value);
    }
    else if (type == DFPlayerPlayFinished) {
      if (songPlaying && millis() - songStartTime >= SONG_IGNORE_TIME) {
        endSong();
      }
    }
  }
}

// ---------- Start the song and its LCD screen ----------
void startSong() {
  playAudio(AUDIO_SPECIAL);
  songPlaying = true;
  songStartTime = millis();
}

void endSong() {
  songPlaying = false;
  Serial.println("Song screen ended");

  // Do not overwrite a passcode that is being typed
  if (enteredCode.length() == 0) {
    showEntryScreen();
  }
}

void checkSongTimeout() {
  if (!songPlaying) {
    return;
  }

  unsigned long limit = playerReady ? SONG_TIMEOUT : SONG_NO_PLAYER_TIME;

  if (millis() - songStartTime >= limit) {
    endSong();
  }
}

// ---------- Keypad lockout ----------
void checkLockout() {
  if (lockedOut && millis() - lockoutStartTime >= LOCKOUT_TIME) {
    lockedOut = false;
    failedAttempts = 0;
    enteredCode = "";
    Serial.println("Keypad unlocked");
    showEntryScreen();
  }
}

// ---------- Debounced button: returns true once per press ----------
bool exitButtonPressed() {
  int reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonReading) {
    lastButtonReading = reading;
    buttonChangeTime = millis();
  }

  if (millis() - buttonChangeTime >= BUTTON_DEBOUNCE_TIME && reading != buttonState) {
    buttonState = reading;

    if (buttonState == LOW) {
      return true;
    }
  }

  return false;
}

// ---------- Handle a key press ----------
void handleKey(char key) {
  // Ignore the keypad during lockout
  if (lockedOut) {
    return;
  }

  if (key == '*') {
    enteredCode = "";
    Serial.println("Entry cleared");
    showEntryScreen();
  }
  else if (key == '#') {
    if (enteredCode.length() == 0) {
      return;
    }

    if (enteredCode == PASSCODE) {
      Serial.println("Correct passcode");
      failedAttempts = 0;
      playAudio(AUDIO_GRANTED);
      unlockDoor();
    } else if (enteredCode == AUDIO_CODE) {
      Serial.println("Audio code entered");
      startSong();
    } else {
      wrongPasscode();
    }

    enteredCode = "";
    showEntryScreen();
  }
  else {
    if (enteredCode.length() < MAX_LENGTH) {
      enteredCode += key;
      showEntryScreen();
    }
  }
}

// ---------- Handle a scanned card ----------
void handleCard(const byte *uid) {
  Serial.print("Card UID: ");

  for (byte i = 0; i < 4; i++) {
    if (uid[i] < 0x10) {
      Serial.print('0');
    }

    Serial.print(uid[i], HEX);

    if (i < 3) {
      Serial.print(':');
    }
  }

  Serial.println();

  enteredCode = "";

  if (isAllowedCard(uid)) {
    Serial.println("Access granted");
    playAudio(AUDIO_GRANTED);
    unlockDoor();
  } else {
    Serial.println("Access denied");
    playAudio(AUDIO_DENIED);
    showMessage("Access Denied", "Unknown Card");
    delay(2000);
  }

  showEntryScreen();
}

bool isAllowedCard(const byte *uid) {
  for (byte i = 0; i < CARD_COUNT; i++) {
    if (memcmp(uid, allowedCards[i], 4) == 0) {
      return true;
    }
  }

  return false;
}

// ---------- RC522 register access ----------
void writeRegister(byte reg, byte value) {
  SPI.beginTransaction(rfidSPI);
  digitalWrite(RFID_SS, LOW);
  SPI.transfer((reg << 1) & 0x7E);
  SPI.transfer(value);
  digitalWrite(RFID_SS, HIGH);
  SPI.endTransaction();
}

byte readRegister(byte reg) {
  SPI.beginTransaction(rfidSPI);
  digitalWrite(RFID_SS, LOW);
  SPI.transfer(((reg << 1) & 0x7E) | 0x80);
  byte value = SPI.transfer(0x00);
  digitalWrite(RFID_SS, HIGH);
  SPI.endTransaction();
  return value;
}

// ---------- RC522 setup ----------
void initRC522() {
  digitalWrite(RFID_RST, LOW);
  delay(50);
  digitalWrite(RFID_RST, HIGH);
  delay(50);

  writeRegister(CommandReg, 0x0F);    // soft reset
  delay(50);

  writeRegister(TxModeReg, 0x00);
  writeRegister(RxModeReg, 0x00);
  writeRegister(ModWidthReg, 0x26);

  writeRegister(TModeReg, 0x8D);
  writeRegister(TPrescalerReg, 0x3E);
  writeRegister(TReloadRegH, 0);
  writeRegister(TReloadRegL, 30);

  writeRegister(TxASKReg, 0x40);
  writeRegister(ModeReg, 0x3D);

  // Antenna on
  writeRegister(TxControlReg, readRegister(TxControlReg) | 0x03);
  delay(10);
}

void checkRC522() {
  byte version = readRegister(VersionReg);
  byte antenna = readRegister(TxControlReg);

  if (version == 0x00 || version == 0xFF || (antenna & 0x03) != 0x03) {
    Serial.println("Restarting RC522");
    initRC522();
  }
}

// ---------- Send data to a card and get its reply ----------
bool transceive(const byte *sendData, byte sendLength,
                byte *response, byte responseSize,
                byte txLastBits,
                byte &responseLength, byte &rxLastBits) {
  writeRegister(CommandReg, 0x00);       // idle
  writeRegister(ComIrqReg, 0x7F);        // clear interrupt flags
  writeRegister(FIFOLevelReg, 0x80);     // clear FIFO

  for (byte i = 0; i < sendLength; i++) {
    writeRegister(FIFODataReg, sendData[i]);
  }

  writeRegister(BitFramingReg, txLastBits);
  writeRegister(CommandReg, 0x0C);       // transceive
  writeRegister(BitFramingReg, txLastBits | 0x80);

  bool received = false;
  unsigned long startTime = millis();

  while (millis() - startTime < 40) {
    byte irq = readRegister(ComIrqReg);

    if (irq & 0x30) {      // data received or command finished
      received = true;
      break;
    }

    if (irq & 0x01) {      // RC522 timer expired
      break;
    }
  }

  writeRegister(BitFramingReg, txLastBits);

  if (!received) {
    return false;
  }

  if (readRegister(ErrorReg) & 0x1B) {
    return false;
  }

  responseLength = readRegister(FIFOLevelReg);

  if (responseLength == 0 || responseLength > responseSize) {
    return false;
  }

  for (byte i = 0; i < responseLength; i++) {
    response[i] = readRegister(FIFODataReg);
  }

  rxLastBits = readRegister(ControlReg) & 0x07;

  return true;
}

// ---------- CRC used by RFID cards ----------
void calculateCRC(const byte *data, byte length, byte *result) {
  uint16_t crc = 0x6363;

  for (byte i = 0; i < length; i++) {
    uint8_t b = data[i] ^ (uint8_t)(crc & 0xFF);
    b ^= (uint8_t)(b << 4);
    crc = (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
  }

  result[0] = crc & 0xFF;
  result[1] = crc >> 8;
}

// ---------- Read a 4-byte card UID ----------
bool readCard(byte *uid) {
  byte response[10];
  byte length = 0;
  byte lastBits = 0;

  // Step 1: look for a new card (REQA, 7 bits)
  byte request = 0x26;
  writeRegister(CollReg, 0x00);

  if (!transceive(&request, 1, response, sizeof(response), 7, length, lastBits)) {
    return false;
  }

  if (length != 2 || lastBits != 0) {
    return false;
  }

  // Step 2: anticollision, get the UID
  byte antiCollision[2] = {0x93, 0x20};

  if (!transceive(antiCollision, 2, response, sizeof(response), 0, length, lastBits)) {
    return false;
  }

  if (length != 5) {
    return false;
  }

  byte checkByte = response[0] ^ response[1] ^ response[2] ^ response[3];

  if (checkByte != response[4]) {
    return false;
  }

  // Step 3: select the card
  byte select[9];
  select[0] = 0x93;
  select[1] = 0x70;

  for (byte i = 0; i < 5; i++) {
    select[i + 2] = response[i];
  }

  calculateCRC(select, 7, &select[7]);

  for (byte i = 0; i < 4; i++) {
    uid[i] = response[i];
  }

  if (!transceive(select, 9, response, sizeof(response), 0, length, lastBits)) {
    return false;
  }

  if (length != 3) {
    return false;
  }

  // Step 4: halt the card so one tap is read only once
  byte halt[4] = {0x50, 0x00, 0x00, 0x00};
  calculateCRC(halt, 2, &halt[2]);
  transceive(halt, 4, response, sizeof(response), 0, length, lastBits);

  return true;
}

// ---------- Scan the keypad once ----------
char scanKeypad() {
  for (byte r = 0; r < ROWS; r++) {
    digitalWrite(rowPins[r], LOW);
    delayMicroseconds(10);

    for (byte c = 0; c < COLS; c++) {
      if (digitalRead(colPins[c]) == LOW) {
        digitalWrite(rowPins[r], HIGH);
        return keys[r][c];
      }
    }

    digitalWrite(rowPins[r], HIGH);
  }

  return 0;
}

// ---------- Debounced key: returns once per press ----------
char getKey() {
  static char lastReading = 0;
  static char stableKey = 0;
  static unsigned long changeTime = 0;

  char reading = scanKeypad();

  if (reading != lastReading) {
    lastReading = reading;
    changeTime = millis();
  }

  if (millis() - changeTime >= DEBOUNCE_TIME && reading != stableKey) {
    stableKey = reading;

    if (stableKey != 0) {
      return stableKey;
    }
  }

  return 0;
}

// ---------- LCD functions ----------
void initLCD() {
  lcd.init();
  lcd.backlight();
  lcd.clear();
}

void showMessage(const char *line1, const char *line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// Shows the screen that matches the current state
void showEntryScreen() {
  if (lockedOut) {
    showMessage("Too Many Tries", "Keypad Locked");
    return;
  }

  if (songPlaying && enteredCode.length() == 0) {
    showMessage(" nandana sihina", "     gange");
    return;
  }

  lcd.clear();
  lcd.setCursor(0, 0);

  if (enteredCode.length() == 0) {
    lcd.print("Scan Card or");
    lcd.setCursor(0, 1);
    lcd.print("Enter Passcode");
  } else {
    lcd.print("Enter Passcode:");
    lcd.setCursor(0, 1);

    for (unsigned int i = 0; i < enteredCode.length(); i++) {
      lcd.print('*');
    }
  }
}

// ---------- Unlock the door ----------
void unlockDoor() {
  Serial.println("Door OPEN.");

  unsigned long startTime = millis();
  digitalWrite(RELAY_PIN, RELAY_ON);

  delay(200);        // let switching noise settle
  initLCD();         // recover the LCD if noise corrupted it
  showMessage("Access Granted", "Door Open");

  while (millis() - startTime < UNLOCK_TIME) {
    delay(10);
  }

  digitalWrite(RELAY_PIN, RELAY_OFF);

  delay(200);
  initLCD();
  showMessage("Door Closed", "Door Locked");
  Serial.println("Door LOCKED.");
  delay(1500);

  // Restart the reader after relay switching
  initRC522();

  // Ignore a card that is still resting on the reader
  byte ignoredUid[4];
  readCard(ignoredUid);
}

// ---------- Wrong passcode ----------
void wrongPasscode() {
  failedAttempts++;

  Serial.print("Incorrect passcode, attempt ");
  Serial.print(failedAttempts);
  Serial.print(" of ");
  Serial.println(MAX_ATTEMPTS);

  playAudio(AUDIO_DENIED);

  if (failedAttempts >= MAX_ATTEMPTS) {
    lockedOut = true;
    lockoutStartTime = millis();
    Serial.println("Keypad locked for 30 seconds");
    return;   // the lock screen is shown next
  }

  showMessage("Incorrect", "Passcode");
  delay(2000);
}