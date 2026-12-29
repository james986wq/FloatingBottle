# FloatingBottle Sand + Water (M5StickS3) Version 2.0.0

## Included
- Standalone M5StickS3 Arduino/PlatformIO project. No PC link and no serial control.
- Two modes. Button A switches between them; Button B hides or shows the ship (water mode only).
  - **WATER** (default): a "Liquid Wave Paperweight" with two liquids and a ship.
  - **SAND**: golden dry sand in a dune.
- Both modes fill **56% of the screen** at start (more than half) and keep that amount.
- The screen shows only the simulation: pure black background in sand mode; in water mode the dark royal blue oil layer fills the space above the water (as in the ocean picture). No top bar and no text.
- Tilt control: the gyroscope and accelerometer follow gravity. The sand and the liquids flow to the low side of the screen.

## Controls
- **Button A**: switch between WATER and SAND. Each switch starts a fresh, full scene for the new mode.
- **Button B**: hide or show the ship. This works in WATER mode only. The ship never shows in SAND mode.
- **Tilt**: rotate the device to move the sand or the liquids.

## WATER mode: Liquid Wave Paperweight ("Unsinkable" Ship)
- **Closed, full container:** a closed, incompressible, two-layer immiscible fluid: dyed water on the bottom (56% of the screen) and clear mineral oil on top. There are no air pockets. When you tilt the device, water flows down one side and pushes oil up the other side: a closed loop.
- **Density stratification:** water (about 1.00) under mineral oil (about 0.80 to 0.85). The ship sits between them (about 0.90 to 0.95). The walls act oleophilic, so water does not cling to the sides.
- **Slow, tall internal waves:** the restoring force at the boundary between the two liquids is small. It is set by the reduced gravity g' = g x (water density - oil density) / water density (about 15% to 20% of g). Tilt gives tall, slow rolling waves, not small fast splashes.
- **Viscosity and damping:** the mineral oil is thick. Short ripples die out quickly, while long waves roll on smoothly.
- **Ship buoyancy and righting torque:** the ship sinks through the oil and floats on the water (oil < ship < water in density). Its center of mass is weighted below its center of buoyancy, so it rights itself: it rides the wave height, leans with the wave slope and returns upright against gravity, even when the device is upside down.
- **Look:** deep royal blue oil; glowing cyan water with bright white foam on the wave crests and along the surface. The ship is a small golden-hull sailing ship with white sails and a red flag.

## SAND mode
- Dry sand grains: each grain falls along gravity and slides diagonally when a grain blocks it.
- Starts with a dune that fills 56% of the screen. The grain count never changes.
- Golden sand tones with a bright lit surface and darker grains at depth; black background.

## Build and flash
- Build with PlatformIO: `pio run` (environment `m5stick-s3`).
- `FloatingBottle_Sand_Water_0x0.bin` (project root) is the complete image to write at offset `0x0`:

```
esptool.py --chip esp32s3 write_flash 0x0 FloatingBottle_Sand_Water_0x0.bin
```

- The merged image holds the bootloader (`0x0`), the partition table (`0x8000`), the OTA data (`0xE000`) and the application firmware (`0x10000`).
