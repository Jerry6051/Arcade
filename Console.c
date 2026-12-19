#include <Adafruit_GFX.h>
#include <Adafruit_TFTLCD_NanoOnly.h>
#include <ArduinoBLE.h>

#define LCD_CS A3
#define LCD_CD A2
#define LCD_WR A1
#define LCD_RD A0
#define LCD_RESET -1

Adafruit_TFTLCD tft(LCD_CS, LCD_CD, LCD_WR, LCD_RD, LCD_RESET);

#define BLACK   0x0000
#define WHITE   0xFFFF
#define RED     0xF800
#define GREEN   0x07E0
#define BLUE    0x001F
#define CYAN    0x07FF
#define YELLOW  0xFFE0
#define ORANGE  0xFD20
#define PURPLE  0x780F
#define GRAY    0x8410

enum Input { IN_NONE, IN_LEFT, IN_RIGHT, IN_UP, IN_ROTL, IN_DOWN, IN_DROP, IN_SELECT, IN_BACK };
const char* CTRL_SERVICE_UUID = "180C";
const char* CTRL_CHAR_UUID    = "2A56";

const int CMD_NONE = 0, CMD_ROT_LEFT = 1, CMD_ROT_RIGHT = 2, CMD_BUTTON = 3,
          CMD_MOVE_LEFT = 4, CMD_MOVE_RIGHT = 5, CMD_BUTTON2 = 6;

const int   LR_AXIS = 1;
const float LR_SIGN = 1.0;
const float PADDLE_DEADZONE = 0.1;
const bool  DEBUG_TILT = false;

BLEDevice controller;
BLECharacteristic imuChar;
bool bleReady = false;
bool controllerConnected = false;
float accelG[3] = { 0, 0, 1 };
int pendingCmd = CMD_NONE;
uint16_t lastEventId = 0;
bool haveEventId = false;
uint8_t lastBackCount = 0;
bool haveBackCount = false;
bool backRequested = false;

BLECharacteristic modeChar;
uint8_t controllerMode = 0;

void setControllerMode(uint8_t m) {
  controllerMode = m;
  if (controllerConnected && modeChar && modeChar.canWrite()) modeChar.writeValue(m);
}

void drawStatus() {
  uint16_t color = controllerConnected ? GREEN : RED;
  tft.fillRect(434, 2, 46, 16, BLACK);
  tft.fillCircle(443, 10, 5, color);
  tft.setTextSize(1);
  tft.setTextColor(color);
  tft.setCursor(452, 7);
  tft.print("BLE");
}

void startScan() {
  BLE.scanForUuid(CTRL_SERVICE_UUID);
  Serial.println("Scanning for controller (NanoIMU)...");
}

void setupBLE() {
  if (!BLE.begin()) {
    Serial.println("BLE failed to start - Serial controls still work");
    return;
  }
  bleReady = true;
  Serial.print("My address: ");
  Serial.println(BLE.address());
  startScan();
}

void tryConnectController() {
  BLEDevice dev = BLE.available();
  if (!dev) return;

  BLE.stopScan();
  Serial.print("Found controller: ");
  Serial.println(dev.address());

  if (!dev.connect()) {
    Serial.println("Connect failed, rescanning");
    startScan();
    return;
  }
  if (!dev.discoverAttributes()) {
    Serial.println("Couldn't read its services, rescanning");
    dev.disconnect();
    startScan();
    return;
  }
  imuChar = dev.characteristic(CTRL_CHAR_UUID);
  if (!imuChar || !imuChar.canSubscribe() || !imuChar.subscribe()) {
    Serial.println("Couldn't subscribe to sensor data, rescanning");
    dev.disconnect();
    startScan();
    return;
  }
  controller = dev;
  controllerConnected = true;
  modeChar = dev.characteristic("2A57");
  setControllerMode(controllerMode);
  Serial.println("Controller connected!");
  drawStatus();
}

void updateController() {
  if (!bleReady) return;
  BLE.poll();

  if (!controllerConnected) {
    tryConnectController();
    return;
  }
  if (!controller.connected()) {
    controllerConnected = false;
    accelG[0] = 0; accelG[1] = 0; accelG[2] = 1;
    haveEventId = false;
    pendingCmd = CMD_NONE;
    haveBackCount = false;
    backRequested = false;
    Serial.println("Controller disconnected");
    drawStatus();
    startScan();
    return;
  }

  if (imuChar.valueUpdated()) {
    int16_t packet[6] = { 0 };
    int len = imuChar.readValue(packet, sizeof(packet));
    if (len >= 12) {
      accelG[0] = packet[1] / 1000.0;
      accelG[1] = packet[0] / 1000.0;
      accelG[2] = packet[2] / 1000.0;

      uint16_t info = (uint16_t)packet[4];
      int cmd = info & 0xFF;
      uint8_t backCount = (info >> 10) & 0x3F;
      if (!haveBackCount) { haveBackCount = true; lastBackCount = backCount; }
      else if (backCount != lastBackCount) { lastBackCount = backCount; backRequested = true; }

      uint16_t id = (uint16_t)packet[5];
      if (!haveEventId) { haveEventId = true; lastEventId = id; }
      else if (id != lastEventId) {
        lastEventId = id;
        if (cmd != CMD_BUTTON2) pendingCmd = cmd;
      }
    }
  }

  if (DEBUG_TILT) {
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 300) {
      lastPrint = millis();
      Serial.print("Tilt  X: "); Serial.print(accelG[0], 2);
      Serial.print("  Y: ");     Serial.print(accelG[1], 2);
      Serial.print("  Z: ");     Serial.println(accelG[2], 2);
    }
  }
}

float tiltLR() {
  if (!controllerConnected) return 0;
  float v = LR_SIGN * accelG[LR_AXIS];
  return (fabs(v) < PADDLE_DEADZONE) ? 0 : v;
}

Input controllerInput() {
  if (backRequested) { backRequested = false; return IN_BACK; }
  int cmd = pendingCmd;
  pendingCmd = CMD_NONE;
  switch (cmd) {
    case CMD_ROT_LEFT:   return IN_ROTL;
    case CMD_ROT_RIGHT:  return IN_UP;
    case CMD_BUTTON:     return IN_SELECT;
    case CMD_MOVE_LEFT:  return IN_LEFT;
    case CMD_MOVE_RIGHT: return IN_RIGHT;
    case CMD_BUTTON2:    return IN_BACK;
    default:             return IN_NONE;
  }
}

Input keyToInput(char c) {
  switch (c) {
    case 'a': case 'A': return IN_LEFT;
    case 'd': case 'D': return IN_RIGHT;
    case 'w': case 'W': return IN_UP;
    case 'q': case 'Q': return IN_ROTL;
    case 's': case 'S': return IN_DOWN;
    case 'x': case 'X': return IN_DROP;
    case 'e': case 'E': return IN_SELECT;
    case 'm': case 'M': return IN_BACK;
    default: return IN_NONE;
  }
}

Input getInput() {
  updateController();

  while (Serial.available()) {
    Input in = keyToInput(Serial.read());
    if (in != IN_NONE) return in;
  }
  return controllerInput();
}

enum State { ST_MENU, ST_TETRIS, ST_BREAKOUT, ST_INVADERS };
State state = ST_MENU;
const int NUM_GAMES = 3;
int selectedGame = 0;

void drawMenu();
void tetrisStart();
void tetrisUpdate(Input in);
void breakoutStart();
void breakoutUpdate(Input in);
void invadersStart();
void invadersUpdate(Input in);

void setup() {
  Serial.begin(9600);

  for (int p = 2; p <= 9; p++) pinMode(p, OUTPUT);
  pinMode(A0, OUTPUT);
  pinMode(A1, OUTPUT);
  pinMode(A2, OUTPUT);
  pinMode(A3, OUTPUT);

  tft.begin(0x8357);
  tft.setRotation(1);
  randomSeed(analogRead(A6));

  setupBLE();
  drawMenu();
}

void loop() {
  Input in = getInput();
  switch (state) {
    case ST_MENU:
      if (in == IN_LEFT  && selectedGame > 0)             { selectedGame--; drawMenu(); }
      if (in == IN_RIGHT && selectedGame < NUM_GAMES - 1) { selectedGame++; drawMenu(); }
      if (in == IN_SELECT || in == IN_DOWN) {
        if (selectedGame == 0)      { state = ST_TETRIS;   setControllerMode(1); tetrisStart(); }
        else if (selectedGame == 1) { state = ST_BREAKOUT; setControllerMode(2); breakoutStart(); }
        else                        { state = ST_INVADERS; setControllerMode(2); invadersStart(); }
      }
      break;
    case ST_TETRIS:   tetrisUpdate(in);   break;
    case ST_BREAKOUT: breakoutUpdate(in); break;
    case ST_INVADERS: invadersUpdate(in); break;
  }
}

void goToMenu() {
  setControllerMode(0);
  state = ST_MENU;
  drawMenu();
}

const uint16_t ALIEN_FRAMES[2][8] = {
  { 0b00100000100, 0b00010001000, 0b00111111100, 0b01101110110,
    0b11111111111, 0b10111111101, 0b10100000101, 0b00011011000 },
  { 0b00100000100, 0b10010001001, 0b10111111101, 0b11101110111,
    0b11111111111, 0b01111111110, 0b00100000100, 0b01000000010 },
};

void drawAlien(int x, int y, int frame, uint16_t color, int scale) {
  for (int r = 0; r < 8; r++) {
    uint16_t bits = ALIEN_FRAMES[frame][r];
    int c = 0;
    while (c < 11) {
      if (bits & (1 << (10 - c))) {
        int start = c;
        while (c < 11 && (bits & (1 << (10 - c)))) c++;
        tft.fillRect(x + start * scale, y + r * scale, (c - start) * scale, scale, color);
      } else {
        c++;
      }
    }
  }
}

void drawTetrisIcon(int x, int y) {
  int size = 22;
  tft.fillRect(x + size,     y,            size, size, CYAN);
  tft.fillRect(x,            y + size,     size, size, CYAN);
  tft.fillRect(x + size,     y + size,     size, size, CYAN);
  tft.fillRect(x + size * 2, y + size,     size, size, CYAN);
  tft.fillRect(x + size * 3, y + size * 2, size, size, PURPLE);
  tft.fillRect(x + size * 2, y + size * 2, size, size, PURPLE);
  tft.fillRect(x + size,     y + size * 2, size, size, PURPLE);
}

void drawBreakoutIcon(int x, int y) {
  uint16_t rows[3] = { RED, ORANGE, GREEN };
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      tft.fillRect(x + c * 40, y + r * 18, 35, 14, rows[r]);
  tft.fillCircle(x + 58, y + 65, 6, WHITE);
  tft.fillRoundRect(x + 35, y + 82, 50, 8, 3, CYAN);
}

void drawInvadersIcon(int x, int y) {
  drawAlien(x + 42, y, 0, GREEN, 5);
  tft.fillRect(x + 57, y + 60, 26, 8, CYAN);
  tft.fillRect(x + 68, y + 55, 4, 5, CYAN);
  tft.fillRect(x + 69, y + 46, 2, 6, WHITE);
}

const int CARD_W = 140, CARD_H = 145, CARD_Y = 110;
const int CARD_X[NUM_GAMES] = { 20, 170, 320 };
const char* GAME_NAMES[NUM_GAMES] = { "TETRIS", "BREAKOUT", "INVADERS" };
const uint16_t GAME_COLORS[NUM_GAMES] = { CYAN, YELLOW, GREEN };

void drawMenu() {
  tft.fillScreen(BLACK);

  tft.setTextSize(4);
  tft.setTextColor(CYAN);
  tft.setCursor(145, 25);
  tft.print("ARCADE");

  tft.setTextSize(2);
  tft.setTextColor(WHITE);
  tft.setCursor(125, 75);
  tft.print("SELECT YOUR GAME");

  for (int i = 0; i < NUM_GAMES; i++) {
    bool sel = (selectedGame == i);
    uint16_t color = sel ? GAME_COLORS[i] : GRAY;
    tft.drawRoundRect(CARD_X[i], CARD_Y, CARD_W, CARD_H, 6, color);
    if (sel) tft.drawRoundRect(CARD_X[i] + 2, CARD_Y + 2, CARD_W - 4, CARD_H - 4, 6, color);

    tft.setTextSize(2);
    tft.setTextColor(sel ? GAME_COLORS[i] : WHITE);
    tft.setCursor(CARD_X[i] + (CARD_W - (int)strlen(GAME_NAMES[i]) * 12) / 2, 232);
    tft.print(GAME_NAMES[i]);
  }

  drawTetrisIcon(CARD_X[0] + 26, 135);
  drawBreakoutIcon(CARD_X[1] + 12, 130);
  drawInvadersIcon(CARD_X[2], 135);

  drawStatus();
}

const int ROWS = 20, COLS = 10;
const int CELL = 15;
const int BX = 165, BY = 10;

uint8_t board[ROWS][COLS];

const uint16_t PIECES[7][4] = {
  { 0x0F00, 0x2222, 0x00F0, 0x4444 },
  { 0x44C0, 0x8E00, 0x6440, 0x0E20 },
  { 0x4460, 0x0E80, 0xC440, 0x2E00 },
  { 0xCC00, 0xCC00, 0xCC00, 0xCC00 },
  { 0x06C0, 0x8C40, 0x6C00, 0x4620 },
  { 0x0E40, 0x4C40, 0x4E00, 0x4640 },
  { 0x0C60, 0x4C80, 0xC600, 0x2640 },
};
const uint16_t PIECE_COLOR[8] = { BLACK, CYAN, BLUE, ORANGE, YELLOW, GREEN, PURPLE, RED };

int curType, curRot, curX, curY, nextType;
long score;
int linesCleared;
bool tetrisOver;
unsigned long lastFall, fallInterval;

bool pieceCell(int type, int rot, int r, int c) {
  return PIECES[type][rot] & (0x8000 >> (r * 4 + c));
}

void drawCell(int col, int row, uint16_t color) {
  if (row < 0) return;
  tft.fillRect(BX + col * CELL, BY + row * CELL, CELL - 1, CELL - 1, color);
}

void drawPiece(int type, int rot, int x, int y, uint16_t color) {
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (pieceCell(type, rot, r, c)) drawCell(x + c, y + r, color);
}

bool fits(int type, int rot, int x, int y) {
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++) {
      if (!pieceCell(type, rot, r, c)) continue;
      int bx = x + c, by = y + r;
      if (bx < 0 || bx >= COLS || by >= ROWS) return false;
      if (by >= 0 && board[by][bx] != 0) return false;
    }
  return true;
}

void drawWholeBoard() {
  for (int r = 0; r < ROWS; r++)
    for (int c = 0; c < COLS; c++)
      drawCell(c, r, PIECE_COLOR[board[r][c]]);
}

void drawStats() {
  tft.fillRect(340, 45, 135, 20, BLACK);
  tft.fillRect(340, 105, 135, 20, BLACK);
  tft.setTextSize(2);
  tft.setTextColor(WHITE);
  tft.setCursor(340, 45);  tft.print(score);
  tft.setCursor(340, 105); tft.print(linesCleared);
}

void drawNext() {
  tft.fillRect(340, 170, 4 * CELL, 4 * CELL, BLACK);
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (pieceCell(nextType, 0, r, c))
        tft.fillRect(340 + c * CELL, 170 + r * CELL, CELL - 1, CELL - 1,
                     PIECE_COLOR[nextType + 1]);
}

void drawTetrisScreen() {
  tft.fillScreen(BLACK);
  tft.drawRect(BX - 2, BY - 2, COLS * CELL + 3, ROWS * CELL + 3, WHITE);

  tft.setTextSize(3);
  tft.setTextColor(CYAN);
  tft.setCursor(12, 15);
  tft.print("TETRIS");

  tft.setTextSize(1);
  tft.setTextColor(GRAY);
  const char* help[] = { "SWING  move", "TWIST  rotate", "BTN 1  drop", "BTN 2  menu" };
  for (int i = 0; i < 4; i++) { tft.setCursor(12, 70 + i * 16); tft.print(help[i]); }

  tft.setTextSize(2);
  tft.setTextColor(YELLOW);
  tft.setCursor(340, 20);  tft.print("SCORE");
  tft.setCursor(340, 80);  tft.print("LINES");
  tft.setCursor(340, 145); tft.print("NEXT");
  drawStats();
  drawStatus();
}

void showGameOver() {
  tetrisOver = true;
  tft.fillRect(BX + 5, 120, COLS * CELL - 10, 70, BLACK);
  tft.drawRect(BX + 5, 120, COLS * CELL - 10, 70, RED);
  tft.setTextSize(2);
  tft.setTextColor(RED);
  tft.setCursor(BX + 22, 130); tft.print("GAME");
  tft.setCursor(BX + 70, 130); tft.print("OVER");
  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(BX + 12, 160); tft.print("BTN 1 = again");
  tft.setCursor(BX + 12, 174); tft.print("BTN 2 = menu");
}

void spawnPiece() {
  curType = nextType;
  nextType = random(7);
  curRot = 0;
  curX = 3;
  curY = 0;
  if (!fits(curType, curRot, curX, curY)) {
    showGameOver();
    return;
  }
  drawPiece(curType, curRot, curX, curY, PIECE_COLOR[curType + 1]);
  drawNext();
}

void tetrisStart() {
  memset(board, 0, sizeof(board));
  score = 0;
  linesCleared = 0;
  tetrisOver = false;
  fallInterval = 700;
  drawTetrisScreen();
  nextType = random(7);
  spawnPiece();
  lastFall = millis();
}

bool tryMove(int dx, int dy, int dRot) {
  int newRot = (curRot + dRot) & 3;
  if (!fits(curType, newRot, curX + dx, curY + dy)) return false;
  drawPiece(curType, curRot, curX, curY, BLACK);
  curX += dx;
  curY += dy;
  curRot = newRot;
  drawPiece(curType, curRot, curX, curY, PIECE_COLOR[curType + 1]);
  return true;
}

void clearFullLines() {
  int cleared = 0;
  for (int r = ROWS - 1; r >= 0; r--) {
    bool full = true;
    for (int c = 0; c < COLS; c++)
      if (board[r][c] == 0) { full = false; break; }
    if (!full) continue;

    for (int rr = r; rr > 0; rr--)
      memcpy(board[rr], board[rr - 1], COLS);
    memset(board[0], 0, COLS);
    cleared++;
    r++;
  }
  if (cleared == 0) return;

  const int points[5] = { 0, 100, 300, 500, 800 };
  score += points[cleared];
  linesCleared += cleared;
  fallInterval = max(150, 700 - linesCleared * 25);
  drawWholeBoard();
  drawStats();
}

void lockPiece() {
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (pieceCell(curType, curRot, r, c) && curY + r >= 0)
        board[curY + r][curX + c] = curType + 1;
  clearFullLines();
  spawnPiece();
}

void tetrisUpdate(Input in) {
  if (tetrisOver) {
    if (in == IN_SELECT) tetrisStart();
    if (in == IN_BACK)   goToMenu();
    return;
  }

  switch (in) {
    case IN_LEFT:  tryMove(-1, 0, 0); break;
    case IN_RIGHT: tryMove(1, 0, 0);  break;
    case IN_UP:
      if (!tryMove(0, 0, 1) && !tryMove(-1, 0, 1)) tryMove(1, 0, 1);
      break;
    case IN_ROTL:
      if (!tryMove(0, 0, 3) && !tryMove(-1, 0, 3)) tryMove(1, 0, 3);
      break;
    case IN_SELECT:
    case IN_DROP:
      while (tryMove(0, 1, 0)) {}
      lockPiece();
      lastFall = millis();
      break;
    case IN_BACK:
      goToMenu();
      return;
    default: break;
  }

  if (!tetrisOver && millis() - lastFall >= fallInterval) {
    lastFall = millis();
    if (!tryMove(0, 1, 0)) lockPiece();
  }
}

const int SCREEN_W = 480, SCREEN_H = 320;
const int TOP_BAR = 32;

const int BR_ROWS = 5, BR_COLS = 8;
const int BRICK_W = 56, BRICK_H = 16;
const int BRICK_STEP_X = 60, BRICK_STEP_Y = 20;
const int BRICK_X0 = 2, BRICK_Y0 = 45;
const uint16_t BRICK_COLOR[BR_ROWS] = { RED, ORANGE, YELLOW, GREEN, CYAN };
bool bricks[BR_ROWS][BR_COLS];
int bricksLeft;

const int PADDLE_W = 70, PADDLE_H = 8, PADDLE_Y = 300, PADDLE_SPEED = 6;
int paddleX, paddleDir;

const int BALL_R = 4;
float ballX, ballY, ballVX, ballVY;
bool ballOnPaddle;

int lives;
long brScore;
bool breakoutOver;
unsigned long lastFrame;

void drawTopBar() {
  tft.fillRect(0, 0, SCREEN_W, TOP_BAR - 1, BLACK);
  tft.setTextSize(2);
  tft.setTextColor(WHITE);
  tft.setCursor(10, 8);  tft.print("SCORE "); tft.print(brScore);
  tft.setCursor(290, 8); tft.print("LIVES "); tft.print(lives);
  tft.drawFastHLine(0, TOP_BAR - 1, SCREEN_W, GRAY);
  drawStatus();
}

void drawLaunchHint(bool show) {
  tft.setTextSize(2);
  tft.setTextColor(show ? GRAY : BLACK);
  tft.setCursor(138, 210);
  tft.print("BUTTON 1 = LAUNCH");
}

void resetBall() {
  ballOnPaddle = true;
  ballX = paddleX + PADDLE_W / 2;
  ballY = PADDLE_Y - BALL_R - 1;
  ballVX = 2;
  ballVY = -3;
  drawLaunchHint(true);
}

void breakoutStart() {
  tft.fillScreen(BLACK);
  for (int r = 0; r < BR_ROWS; r++)
    for (int c = 0; c < BR_COLS; c++) {
      bricks[r][c] = true;
      tft.fillRect(BRICK_X0 + c * BRICK_STEP_X, BRICK_Y0 + r * BRICK_STEP_Y,
                   BRICK_W, BRICK_H, BRICK_COLOR[r]);
    }
  bricksLeft = BR_ROWS * BR_COLS;
  lives = 3;
  brScore = 0;
  breakoutOver = false;
  paddleX = (SCREEN_W - PADDLE_W) / 2;
  paddleDir = 0;
  drawTopBar();
  tft.fillRect(paddleX, PADDLE_Y, PADDLE_W, PADDLE_H, CYAN);
  resetBall();
  lastFrame = millis();
}

void breakoutEnd(bool won) {
  breakoutOver = true;
  uint16_t color = won ? GREEN : RED;
  tft.fillRect(140, 130, 200, 80, BLACK);
  tft.drawRect(140, 130, 200, 80, color);
  tft.setTextSize(3);
  tft.setTextColor(color);
  tft.setCursor(won ? 167 : 158, 145);
  tft.print(won ? "YOU WIN" : "GAME OVER");
  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(156, 185);
  tft.print("BTN 1 = again   BTN 2 = menu");
}

void checkBrickHit() {
  int px = (int)ballX;
  int py = (int)(ballY + (ballVY < 0 ? -BALL_R : BALL_R));
  if (py < BRICK_Y0 || py >= BRICK_Y0 + BR_ROWS * BRICK_STEP_Y) return;

  int r = (py - BRICK_Y0) / BRICK_STEP_Y;
  int c = (px - BRICK_X0) / BRICK_STEP_X;
  if (c < 0 || c >= BR_COLS || !bricks[r][c]) return;

  int bx = BRICK_X0 + c * BRICK_STEP_X;
  int by = BRICK_Y0 + r * BRICK_STEP_Y;
  if (px < bx || px >= bx + BRICK_W || py < by || py >= by + BRICK_H) return;

  bricks[r][c] = false;
  tft.fillRect(bx, by, BRICK_W, BRICK_H, BLACK);
  ballVY = -ballVY;
  brScore += 10;
  bricksLeft--;
  drawTopBar();
}

void breakoutUpdate(Input in) {
  if (breakoutOver) {
    if (in == IN_SELECT) breakoutStart();
    if (in == IN_BACK)   goToMenu();
    return;
  }

  switch (in) {
    case IN_LEFT:  paddleDir = -1; break;
    case IN_RIGHT: paddleDir = 1;  break;
    case IN_DROP:  paddleDir = 0;  break;
    case IN_SELECT:
      if (ballOnPaddle) { ballOnPaddle = false; drawLaunchHint(false); }
      break;
    case IN_BACK:
      goToMenu();
      return;
    default: break;
  }

  if (millis() - lastFrame < 16) return;
  lastFrame = millis();

  int oldX = paddleX;
  int move = controllerConnected ? (int)(tiltLR() * 14) : paddleDir * PADDLE_SPEED;
  paddleX = constrain(paddleX + move, 0, SCREEN_W - PADDLE_W);
  if (paddleX != oldX) {
    tft.fillRect(oldX, PADDLE_Y, PADDLE_W, PADDLE_H, BLACK);
    tft.fillRect(paddleX, PADDLE_Y, PADDLE_W, PADDLE_H, CYAN);
  }

  tft.fillCircle((int)ballX, (int)ballY, BALL_R, BLACK);

  if (ballOnPaddle) {
    ballX = paddleX + PADDLE_W / 2;
    ballY = PADDLE_Y - BALL_R - 1;
  } else {
    ballX += ballVX;
    ballY += ballVY;

    if (ballX - BALL_R < 0)         { ballX = BALL_R;                ballVX = fabs(ballVX); }
    if (ballX + BALL_R >= SCREEN_W) { ballX = SCREEN_W - 1 - BALL_R; ballVX = -fabs(ballVX); }
    if (ballY - BALL_R <= TOP_BAR)  { ballY = TOP_BAR + 1 + BALL_R;  ballVY = fabs(ballVY); }

    if (ballVY > 0 &&
        ballY + BALL_R >= PADDLE_Y && ballY + BALL_R <= PADDLE_Y + PADDLE_H + 4 &&
        ballX >= paddleX - BALL_R && ballX <= paddleX + PADDLE_W + BALL_R) {
      float hit = (ballX - (paddleX + PADDLE_W / 2.0)) / (PADDLE_W / 2.0);
      ballVX = hit * 4;
      if (fabs(ballVX) < 0.8) ballVX = (ballVX < 0) ? -0.8 : 0.8;
      ballVY = -fabs(ballVY);
      ballY = PADDLE_Y - BALL_R - 1;
    }

    checkBrickHit();
    if (bricksLeft == 0) { breakoutEnd(true); return; }

    if (ballY - BALL_R > SCREEN_H) {
      lives--;
      drawTopBar();
      if (lives <= 0) { breakoutEnd(false); return; }
      resetBall();
    }
  }

  tft.fillCircle((int)ballX, (int)ballY, BALL_R, WHITE);
}

const int INV_ROWS = 5, INV_COLS = 8;
const int INV_SCALE = 3;
const int INV_W = 11 * INV_SCALE, INV_H = 8 * INV_SCALE;
const int INV_STEP_X = 44, INV_STEP_Y = 30;
const int INV_MOVE_X = 8, INV_DROP_Y = 12;
const uint16_t INV_COLOR[INV_ROWS] = { 0xF81F, CYAN, CYAN, GREEN, GREEN };

bool aliens[INV_ROWS][INV_COLS];
int aliensLeft;
int rowX[INV_ROWS], rowY[INV_ROWS], rowFrame[INV_ROWS];
int formDir;
int sweepRow = -1, sweepDx, sweepDy;
unsigned long lastStep;

const int SHIP_W = 26, SHIP_H = 12, SHIP_Y = 294, SHIP_SPEED = 6;
const float SHIP_TILT_GAIN = 14;
int shipX, shipDir;

const int BULLET_W = 2, BULLET_H = 8;
const int PLAYER_BULLET_SPEED = 8, ALIEN_BULLET_SPEED = 4;
bool pBullet;
int pBulletX, pBulletY;

const int MAX_ALIEN_BULLETS = 3;
bool aBullet[MAX_ALIEN_BULLETS];
int aBulletX[MAX_ALIEN_BULLETS], aBulletY[MAX_ALIEN_BULLETS];
unsigned long lastAlienShot;

long invScore;
int invLives, invWave;
bool invOver;
unsigned long invOverTime, invLastFrame;

int alienX(int row, int col) { return rowX[row] + col * INV_STEP_X; }
int alienY(int row) { return rowY[row]; }

uint16_t pixBuf[128];
int pixCount;
bool pixFirst;

void pixBegin(int x0, int y0, int x1, int y1) {
  tft.setAddrWindow(x0, y0, x1, y1);
  pixCount = 0;
  pixFirst = true;
}

void pixPut(uint16_t color) {
  pixBuf[pixCount++] = color;
  if (pixCount == 128) {
    tft.pushColors(pixBuf, pixCount, pixFirst);
    pixFirst = false;
    pixCount = 0;
  }
}

void pixEnd() {
  if (pixCount > 0) tft.pushColors(pixBuf, pixCount, pixFirst);
}

void drawAlienMoved(int ox, int oy, int nx, int ny, int frame, uint16_t color) {
  int x0 = max(min(ox, nx), 0);
  int y0 = max(min(oy, ny), TOP_BAR);
  int x1 = min(max(ox, nx) + INV_W - 1, SCREEN_W - 1);
  int y1 = min(max(oy, ny) + INV_H - 1, SHIP_Y - 1);
  if (x1 < x0 || y1 < y0) return;
  pixBegin(x0, y0, x1, y1);
  for (int y = y0; y <= y1; y++) {
    int sy = y - ny;
    uint16_t bits = (sy >= 0 && sy < INV_H) ? ALIEN_FRAMES[frame][sy / INV_SCALE] : 0;
    for (int x = x0; x <= x1; x++) {
      int sx = x - nx;
      bool on = bits && sx >= 0 && sx < INV_W && (bits & (1 << (10 - sx / INV_SCALE)));
      pixPut(on ? color : BLACK);
    }
  }
  pixEnd();
}

void drawShipMoved(int oldX, uint16_t color) {
  int x0 = min(oldX, shipX);
  int x1 = max(oldX, shipX) + SHIP_W - 1;
  pixBegin(x0, SHIP_Y, x1, SHIP_Y + SHIP_H - 1);
  for (int y = 0; y < SHIP_H; y++)
    for (int x = x0; x <= x1; x++) {
      int sx = x - shipX;
      bool on = sx >= 0 && sx < SHIP_W &&
                (y >= 4 || (sx >= SHIP_W / 2 - 2 && sx < SHIP_W / 2 + 2));
      pixPut(on ? color : BLACK);
    }
  pixEnd();
}

bool invScoreDirty = false;
unsigned long lastScoreDraw = 0;

void invDrawScore() {
  tft.fillRect(82, 8, 84, 16, BLACK);
  tft.setTextSize(2);
  tft.setTextColor(WHITE);
  tft.setCursor(82, 8);
  tft.print(invScore);
  invScoreDirty = false;
  lastScoreDraw = millis();
}

void drawShip(uint16_t color) {
  tft.fillRect(shipX, SHIP_Y + 4, SHIP_W, SHIP_H - 4, color);
  tft.fillRect(shipX + SHIP_W / 2 - 2, SHIP_Y, 4, 4, color);
}

void invDrawTopBar() {
  tft.fillRect(0, 0, SCREEN_W, TOP_BAR - 1, BLACK);
  tft.setTextSize(2);
  tft.setTextColor(WHITE);
  tft.setCursor(10, 8);  tft.print("SCORE "); tft.print(invScore);
  tft.setCursor(170, 8); tft.print("WAVE ");  tft.print(invWave);
  tft.setCursor(290, 8); tft.print("LIVES "); tft.print(invLives);
  tft.drawFastHLine(0, TOP_BAR - 1, SCREEN_W, GRAY);
  drawStatus();
}

void clearAlienBullets() {
  for (int i = 0; i < MAX_ALIEN_BULLETS; i++) {
    if (aBullet[i]) tft.fillRect(aBulletX[i], aBulletY[i], BULLET_W, BULLET_H, BLACK);
    aBullet[i] = false;
  }
}

void invNewWave() {
  for (int r = 0; r < INV_ROWS; r++)
    for (int c = 0; c < INV_COLS; c++) aliens[r][c] = true;
  aliensLeft = INV_ROWS * INV_COLS;
  for (int r = 0; r < INV_ROWS; r++) {
    rowX[r] = 20;
    rowY[r] = 45 + min(invWave - 1, 4) * 8 + r * INV_STEP_Y;
    rowFrame[r] = 0;
  }
  formDir = 1;
  sweepRow = -1;
  pBullet = false;
  for (int i = 0; i < MAX_ALIEN_BULLETS; i++) aBullet[i] = false;

  tft.fillRect(0, TOP_BAR, SCREEN_W, SHIP_Y - TOP_BAR, BLACK);
  for (int r = 0; r < INV_ROWS; r++)
    for (int c = 0; c < INV_COLS; c++)
      drawAlienMoved(alienX(r, c), alienY(r), alienX(r, c), alienY(r), 0, INV_COLOR[r]);

  lastStep = millis();
  lastAlienShot = millis();
}

void invadersStart() {
  tft.fillScreen(BLACK);
  invScore = 0;
  invLives = 3;
  invWave = 1;
  invOver = false;
  shipX = (SCREEN_W - SHIP_W) / 2;
  shipDir = 0;
  invDrawTopBar();
  drawShip(CYAN);
  invNewWave();
  invLastFrame = millis();
}

void invGameOver() {
  invOver = true;
  invOverTime = millis();
  tft.fillRect(140, 130, 200, 80, BLACK);
  tft.drawRect(140, 130, 200, 80, RED);
  tft.setTextSize(3);
  tft.setTextColor(RED);
  tft.setCursor(158, 145);
  tft.print("GAME OVER");
  tft.setTextSize(1);
  tft.setTextColor(WHITE);
  tft.setCursor(156, 185);
  tft.print("BTN 1 = again   BTN 2 = menu");
}

unsigned long stepInterval() {
  long ms = 60 + (long)aliensLeft * 12 - (long)(invWave - 1) * 40;
  return (unsigned long)max(40L, ms);
}

void startSweep() {
  int left = SCREEN_W, right = -1;
  for (int r = 0; r < INV_ROWS; r++)
    for (int c = 0; c < INV_COLS; c++)
      if (aliens[r][c]) {
        left = min(left, alienX(r, c));
        right = max(right, alienX(r, c) + INV_W);
      }
  if (right < 0) return;

  sweepDx = formDir * INV_MOVE_X;
  sweepDy = 0;
  if (right + sweepDx > SCREEN_W - 2 || left + sweepDx < 2) {
    sweepDx = 0;
    sweepDy = INV_DROP_Y;
    formDir = -formDir;
  }
  sweepRow = INV_ROWS - 1;
}

void moveNextRow() {
  while (sweepRow >= 0) {
    int r = sweepRow--;
    bool any = false;
    int newFrame = rowFrame[r] ^ 1;
    for (int c = 0; c < INV_COLS; c++) {
      if (!aliens[r][c]) continue;
      any = true;
      drawAlienMoved(alienX(r, c), alienY(r), alienX(r, c) + sweepDx, alienY(r) + sweepDy,
                     newFrame, INV_COLOR[r]);
    }
    rowX[r] += sweepDx;
    rowY[r] += sweepDy;
    rowFrame[r] = newFrame;
    if (any) break;
  }

  if (sweepRow < 0) {
    for (int r = INV_ROWS - 1; r >= 0; r--)
      for (int c = 0; c < INV_COLS; c++)
        if (aliens[r][c]) {
          if (alienY(r) + INV_H >= SHIP_Y - 2) invGameOver();
          return;
        }
  }
}

bool hitAlien(int x, int y) {
  int r = -1;
  for (int i = 0; i < INV_ROWS; i++)
    if (y >= rowY[i] && y < rowY[i] + INV_H) { r = i; break; }
  if (r < 0 || x < rowX[r]) return false;
  int c = (x - rowX[r]) / INV_STEP_X;
  if (c >= INV_COLS || !aliens[r][c]) return false;
  int ax = alienX(r, c), ay = alienY(r);
  if (x >= ax + INV_W) return false;

  aliens[r][c] = false;
  aliensLeft--;
  tft.fillRect(ax, ay, INV_W, INV_H, BLACK);
  invScore += (INV_ROWS - r) * 10;
  invScoreDirty = true;
  return true;
}

void alienShoot() {
  int slot = -1;
  for (int i = 0; i < MAX_ALIEN_BULLETS; i++) if (!aBullet[i]) { slot = i; break; }
  if (slot < 0) return;

  for (int tries = 0; tries < 8; tries++) {
    int c = random(INV_COLS);
    for (int r = INV_ROWS - 1; r >= 0; r--) {
      if (!aliens[r][c]) continue;
      aBullet[slot] = true;
      aBulletX[slot] = alienX(r, c) + INV_W / 2 - 1;
      aBulletY[slot] = alienY(r) + INV_H + 2;
      return;
    }
  }
}

void playerHit() {
  invLives--;
  invDrawTopBar();
  clearAlienBullets();
  if (invLives <= 0) { invGameOver(); return; }
  drawShip(RED);
  delay(300);
  drawShip(CYAN);
}

void invadersUpdate(Input in) {
  if (invOver) {
    if (in == IN_SELECT && millis() - invOverTime > 1000) invadersStart();
    if (in == IN_BACK) goToMenu();
    return;
  }

  switch (in) {
    case IN_LEFT:  shipDir = -1; break;
    case IN_RIGHT: shipDir = 1;  break;
    case IN_DROP:  shipDir = 0;  break;
    case IN_SELECT:
      if (!pBullet) {
        pBullet = true;
        pBulletX = shipX + SHIP_W / 2 - 1;
        pBulletY = SHIP_Y - BULLET_H;
      }
      break;
    case IN_BACK:
      goToMenu();
      return;
    default: break;
  }

  if (millis() - invLastFrame < 16) return;
  invLastFrame = millis();

  int oldX = shipX;
  int move = controllerConnected ? (int)(tiltLR() * SHIP_TILT_GAIN) : shipDir * SHIP_SPEED;
  shipX = constrain(shipX + move, 0, SCREEN_W - SHIP_W);
  if (shipX != oldX) drawShipMoved(oldX, CYAN);

  if (invScoreDirty && millis() - lastScoreDraw >= 200) invDrawScore();

  if (pBullet) {
    tft.fillRect(pBulletX, pBulletY, BULLET_W, BULLET_H, BLACK);
    pBulletY -= PLAYER_BULLET_SPEED;
    if (pBulletY <= TOP_BAR || hitAlien(pBulletX, pBulletY)) pBullet = false;
    else tft.fillRect(pBulletX, pBulletY, BULLET_W, BULLET_H, WHITE);
  }

  for (int i = 0; i < MAX_ALIEN_BULLETS; i++) {
    if (!aBullet[i]) continue;
    tft.fillRect(aBulletX[i], aBulletY[i], BULLET_W, BULLET_H, BLACK);
    aBulletY[i] += ALIEN_BULLET_SPEED;
    if (aBulletY[i] > SCREEN_H) { aBullet[i] = false; continue; }

    bool hitsShip = aBulletY[i] + BULLET_H >= SHIP_Y && aBulletY[i] <= SHIP_Y + SHIP_H &&
                    aBulletX[i] + BULLET_W >= shipX && aBulletX[i] <= shipX + SHIP_W;
    if (hitsShip) {
      aBullet[i] = false;
      playerHit();
      if (invOver) return;
      continue;
    }
    tft.fillRect(aBulletX[i], aBulletY[i], BULLET_W, BULLET_H, RED);
  }

  if (aliensLeft == 0) {
    invWave++;
    invDrawTopBar();
    invNewWave();
    return;
  }

  if (sweepRow >= 0) {
    moveNextRow();
    if (invOver) return;
  } else if (millis() - lastStep >= stepInterval()) {
    lastStep = millis();
    startSweep();
  }
  unsigned long shotEvery = (unsigned long)max(300L, 1100L - (long)(invWave - 1) * 150);
  if (millis() - lastAlienShot >= shotEvery) {
    lastAlienShot = millis();
    alienShoot();
  }
}
