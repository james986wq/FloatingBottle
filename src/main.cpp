#include <M5Unified.h>
#include <stdint.h>

// FloatingBottle: standalone sand and water simulation.
// This source contains no PC-monitoring or serial-control feature.
// Button A switches between the two simulation modes.

static constexpr int SCREEN_W = 240;
static constexpr int SCREEN_H = 135;
static constexpr int CELL_SIZE = 2;
static constexpr int GRID_W = SCREEN_W / CELL_SIZE;
static constexpr int GRID_H = SCREEN_H / CELL_SIZE;
static constexpr uint8_t EMPTY = 0;
static constexpr uint8_t SAND  = 1;
static constexpr uint8_t WATER = 2;

struct Cell {
  uint8_t type;
  uint8_t shade;
};

static Cell world[GRID_H][GRID_W];
static Cell nextWorld[GRID_H][GRID_W];
static bool sandMode = false;
static bool changed = true;
static uint32_t lastStep = 0;
static uint32_t lastDraw = 0;
static uint32_t rngState = 0xA341316Cu;

static uint32_t random32() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return rngState;
}

static int randomRange(int limit) {
  return limit > 0 ? (int)(random32() % (uint32_t)limit) : 0;
}

static void clearWorld() {
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      world[y][x] = {EMPTY, 0};
    }
  }
}

static bool inside(int x, int y) {
  return x >= 0 && x < GRID_W && y >= 0 && y < GRID_H;
}

static void swapCells(int x1, int y1, int x2, int y2) {
  Cell temp = world[y1][x1];
  world[y1][x1] = world[y2][x2];
  world[y2][x2] = temp;
}

static bool isEmpty(int x, int y) {
  return inside(x, y) && world[y][x].type == EMPTY;
}

static void seedScene() {
  clearWorld();

  // A small starter pour makes the simulation immediately visible.
  for (int y = 8; y < 20; ++y) {
    for (int x = 48; x < 72; ++x) {
      if (randomRange(100) < 72) {
        world[y][x] = {sandMode ? SAND : WATER, (uint8_t)randomRange(4)};
      }
    }
  }
  changed = true;
}

static void updateSand() {
  // Bottom-to-top updates let each grain move at most one cell per step.
  for (int y = GRID_H - 2; y >= 0; --y) {
    const bool leftToRight = (random32() & 1) != 0;
    for (int n = 0; n < GRID_W; ++n) {
      int x = leftToRight ? n : (GRID_W - 1 - n);
      if (world[y][x].type != SAND) continue;

      if (isEmpty(x, y + 1)) {
        swapCells(x, y, x, y + 1);
        continue;
      }

      int first = (random32() & 1) ? -1 : 1;
      int second = -first;

      // Sand slides diagonally when the cell below is blocked.
      if (isEmpty(x + first, y + 1)) {
        swapCells(x, y, x + first, y + 1);
      } else if (isEmpty(x + second, y + 1)) {
        swapCells(x, y, x + second, y + 1);
      }
    }
  }
}

static void updateWater() {
  // Water falls, then spreads sideways with a small preference for open space.
  for (int y = GRID_H - 2; y >= 0; --y) {
    const bool leftToRight = (random32() & 1) != 0;
    for (int n = 0; n < GRID_W; ++n) {
      int x = leftToRight ? n : (GRID_W - 1 - n);
      if (world[y][x].type != WATER) continue;

      if (isEmpty(x, y + 1)) {
        swapCells(x, y, x, y + 1);
        continue;
      }

      int direction = (random32() & 1) ? -1 : 1;
      if (isEmpty(x + direction, y)) {
        swapCells(x, y, x + direction, y);
      } else if (isEmpty(x - direction, y)) {
        swapCells(x, y, x - direction, y);
      } else if (isEmpty(x + direction, y + 1)) {
        swapCells(x, y, x + direction, y + 1);
      } else if (isEmpty(x - direction, y + 1)) {
        swapCells(x, y, x - direction, y + 1);
      }
    }
  }
}

static uint16_t cellColor(const Cell &cell) {
  if (cell.type == SAND) {
    static const uint16_t colors[] = {
      0xE62B, 0xDD29, 0xF68D, 0xCD28
    };
    return colors[cell.shade & 3];
  }

  if (cell.type == WATER) {
    static const uint16_t colors[] = {
      0x23BD, 0x345D, 0x1D5A, 0x45BF
    };
    return colors[cell.shade & 3];
  }

  return 0x0000;
}

static void drawWorld() {
  M5.Display.fillScreen(TFT_BLACK);

  // Draw the cells in a compact pixel-art style.
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      const Cell &cell = world[y][x];
      if (cell.type != EMPTY) {
        M5.Display.fillRect(
          x * CELL_SIZE, y * CELL_SIZE,
          CELL_SIZE, CELL_SIZE, cellColor(cell)
        );
      }
    }
  }

  // Minimal English status bar.
  M5.Display.fillRect(0, 0, SCREEN_W, 15, 0x18E3);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, 0x18E3);
  M5.Display.setCursor(5, 4);
  M5.Display.print(sandMode ? "SAND" : "WATER");
  M5.Display.setCursor(177, 4);
  M5.Display.print("A: SWITCH");
  changed = false;
}

static void switchMode() {
  sandMode = !sandMode;
  // Keep the current scene; convert the existing particles to the new material.
  const uint8_t newType = sandMode ? SAND : WATER;
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      if (world[y][x].type != EMPTY) {
        world[y][x].type = newType;
        world[y][x].shade = (uint8_t)randomRange(4);
      }
    }
  }
  changed = true;
}

void setup() {
  auto config = M5.config();
  M5.begin(config);
  M5.Display.setRotation(1);
  M5.Display.setBrightness(180);
  M5.Display.setTextFont(1);

  rngState ^= (uint32_t)esp_random();
  clearWorld();
  seedScene();
  drawWorld();
}

void loop() {
  M5.update();

  if (M5.BtnA.wasPressed()) {
    switchMode();
  }

  const uint32_t now = millis();
  if (now - lastStep >= 28) {
    lastStep = now;
    if (sandMode) updateSand();
    else updateWater();
    changed = true;
  }

  if (changed && now - lastDraw >= 45) {
    lastDraw = now;
    drawWorld();
  }
}
