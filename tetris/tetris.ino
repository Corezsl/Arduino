#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SPI.h>

// --- TFT Pins ---
#define TFT_CS   42
#define TFT_RST  41
#define TFT_DC   40
#define TFT_MOSI 38
#define TFT_SCLK 39

// --- Joystick Pins ---
#define PIN_JOY_X 1
#define PIN_JOY_Y 2
#define PIN_JOY_SW 3

// --- Grid & Screen Layout Specs ---
#define GRID_W 10
#define GRID_H 20
#define BLOCK_SIZE 6 // 6x6 pixel blocks
#define OFFSET_X 10  // Left margin offset
#define OFFSET_Y 4   // Top margin offset

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

// Tetris Board Array (0 = empty, else stores color)
uint16_t board[GRID_W][GRID_H] = {0};

// Standard Tetromino shapes (4x4 matrix representation)
const uint8_t SHAPES[7][4][4] = {
  // I-Piece
  {{0,0,0,0},{1,1,1,1},{0,0,0,0},{0,0,0,0}},
  // J-Piece
  {{1,0,0,0},{1,1,1,0},{0,0,0,0},{0,0,0,0}},
  // L-Piece
  {{0,0,1,0},{1,1,1,0},{0,0,0,0},{0,0,0,0}},
  // O-Piece
  {{0,1,1,0},{0,1,1,0},{0,0,0,0},{0,0,0,0}},
  // S-Piece
  {{0,1,1,0},{1,1,0,0},{0,0,0,0},{0,0,0,0}},
  // T-Piece
  {{0,1,0,0},{1,1,1,0},{0,0,0,0},{0,0,0,0}},
  // Z-Piece
  {{1,1,0,0},{0,1,1,0},{0,0,0,0},{0,0,0,0}}
};

const uint16_t COLORS[7] = {
  ST7735_CYAN, ST7735_BLUE, ST7735_ORANGE,
  ST7735_YELLOW, ST7735_GREEN, ST7735_MAGENTA, ST7735_RED
};

// Current Piece State
int currentPiece = 0;
uint8_t shape[4][4];
int pieceX = 3, pieceY = 0;
uint32_t lastDrop = 0;
uint32_t dropInterval = 500; // ms per drop tick
uint32_t score = 0;

// Input debounce timers
uint32_t lastMoveTime = 0;
bool btnLastState = HIGH;

void drawBlock(int x, int y, uint16_t color) {
  int screenX = OFFSET_X + (x * BLOCK_SIZE);
  int screenY = OFFSET_Y + (y * BLOCK_SIZE);
  tft.fillRect(screenX, screenY, BLOCK_SIZE - 1, BLOCK_SIZE - 1, color);
}

void drawBoard() {
  for (int x = 0; x < GRID_W; x++) {
    for (int y = 0; y < GRID_H; y++) {
      drawBlock(x, y, board[x][y]);
    }
  }
}

void drawSidebar() {
  // Draw Grid Border Line
  int borderX = OFFSET_X + (GRID_W * BLOCK_SIZE) + 1;
  tft.drawFastVLine(borderX, OFFSET_Y, GRID_H * BLOCK_SIZE, ST7735_WHITE);

  // Draw Score Section
  tft.setCursor(borderX + 6, OFFSET_Y + 10);
  tft.setTextColor(ST7735_WHITE, ST7735_BLACK);
  tft.setTextSize(1);
  tft.print("SCORE");

  tft.setCursor(borderX + 6, OFFSET_Y + 25);
  tft.setTextColor(ST7735_YELLOW, ST7735_BLACK);
  tft.print(score);
}

bool checkCollision(int newX, int newY, uint8_t testShape[4][4]) {
  for (int px = 0; px < 4; px++) {
    for (int py = 0; py < 4; py++) {
      if (testShape[px][py]) {
        int gx = newX + px;
        int gy = newY + py;
        
        if (gx < 0 || gx >= GRID_W || gy >= GRID_H) return true;
        if (gy >= 0 && board[gx][gy] != 0) return true;
      }
    }
  }
  return false;
}

void rotateShape(uint8_t src[4][4], uint8_t dest[4][4]) {
  for (int x = 0; x < 4; x++) {
    for (int y = 0; y < 4; y++) {
      dest[y][3 - x] = src[x][y];
    }
  }
}

void spawnPiece() {
  currentPiece = random(0, 7);
  pieceX = 3;
  pieceY = 0;
  memcpy(shape, SHAPES[currentPiece], sizeof(shape));

  if (checkCollision(pieceX, pieceY, shape)) {
    // Game Over condition
    tft.fillScreen(ST7735_RED);
    tft.setCursor(30, 60);
    tft.setTextColor(ST7735_WHITE);
    tft.setTextSize(2);
    tft.println("GAME OVER");
    delay(3000);
    
    // Reset Game
    memset(board, 0, sizeof(board));
    score = 0;
    tft.fillScreen(ST7735_BLACK);
    drawSidebar();
  }
}

void lockPiece() {
  for (int px = 0; px < 4; px++) {
    for (int py = 0; py < 4; py++) {
      if (shape[px][py]) {
        int gx = pieceX + px;
        int gy = pieceY + py;
        if (gy >= 0) board[gx][gy] = COLORS[currentPiece];
      }
    }
  }

  // Clear completed lines
  for (int y = GRID_H - 1; y >= 0; y--) {
    bool full = true;
    for (int x = 0; x < GRID_W; x++) {
      if (board[x][x] == 0 && board[x][y] == 0) { full = false; break; }
    }
    if (full) {
      score += 100;
      for (int moveY = y; moveY > 0; moveY--) {
        for (int x = 0; x < GRID_W; x++) {
          board[x][moveY] = board[x][moveY - 1];
        }
      }
      for (int x = 0; x < GRID_W; x++) board[x][0] = 0;
      y++; // Re-check row
    }
  }

  drawBoard();
  drawSidebar();
  spawnPiece();
}

void drawActivePiece(uint16_t color) {
  for (int px = 0; px < 4; px++) {
    for (int py = 0; py < 4; py++) {
      if (shape[px][py]) {
        int gx = pieceX + px;
        int gy = pieceY + py;
        if (gy >= 0) drawBlock(gx, gy, color);
      }
    }
  }
}

void handleInput() {
  int xVal = analogRead(PIN_JOY_X);
  int yVal = analogRead(PIN_JOY_Y);
  bool btnState = digitalRead(PIN_JOY_SW);

  // Left / Right Movement (threshold centered around 2048)
  if (millis() - lastMoveTime > 120) {
    if (xVal < 1000) { // Left
      drawActivePiece(ST7735_BLACK);
      if (!checkCollision(pieceX - 1, pieceY, shape)) pieceX--;
      drawActivePiece(COLORS[currentPiece]);
      lastMoveTime = millis();
    } else if (xVal > 3000) { // Right
      drawActivePiece(ST7735_BLACK);
      if (!checkCollision(pieceX + 1, pieceY, shape)) pieceX++;
      drawActivePiece(COLORS[currentPiece]);
      lastMoveTime = millis();
    }
  }

  // Soft Drop (Pushing joystick down)
  if (yVal > 3000) {
    dropInterval = 70; // Fast drop speed
  } else {
    dropInterval = 500; // Normal drop speed
  }

  // Rotate Piece on Button Press (Falling edge)
  if (btnState == LOW && btnLastState == HIGH) {
    uint8_t tempRotated[4][4];
    rotateShape(shape, tempRotated);
    
    drawActivePiece(ST7735_BLACK);
    if (!checkCollision(pieceX, pieceY, tempRotated)) {
      memcpy(shape, tempRotated, sizeof(shape));
    }
    drawActivePiece(COLORS[currentPiece]);
    delay(50); // Button debounce delay
  }
  btnLastState = btnState;
}

void setup() {
  pinMode(PIN_JOY_SW, INPUT_PULLUP);

  // EXPLICIT SPI INITIALIZATION FOR ESP32-S3
  // SPI.begin(SCLK, MISO, MOSI, SS);
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS); 
  
  // High-speed SPI clock initialization
  tft.initR(INITR_BLACKTAB); 
  tft.setRotation(0); 
  tft.fillScreen(ST7735_BLACK);

  randomSeed(analogRead(0));
  drawSidebar();
  spawnPiece();
}

void loop() {
  handleInput();

  // Automatic Gravity Drop
  if (millis() - lastDrop > dropInterval) {
    drawActivePiece(ST7735_BLACK);
    if (!checkCollision(pieceX, pieceY + 1, shape)) {
      pieceY++;
    } else {
      drawActivePiece(COLORS[currentPiece]);
      lockPiece();
    }
    drawActivePiece(COLORS[currentPiece]);
    lastDrop = millis();
  }
}