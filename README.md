# ECE4701 Computer Graphics — 2D Rasterization & Transforms Studio

C++ / OpenGL (GLUT) implementation of fundamental 2D rasterization algorithms and homogeneous matrix transformations, adhering strictly to pixel-by-pixel rendering via `setPixel(x, y)` (`GL_POINTS`).

## Contents
* **`main.cpp`**: 3-window studio comparing DDA vs. Bresenham line rasterization, Midpoint Circle generation (8-way symmetry), and interactive 3×3 matrix transformations (`Translate`, `Rotate`, `Scale`, `Reflect`, `Shear`, and `T × S` vs. `S × T` non-commutativity proof).
* **`bonus_raster_raiders.cpp`**: Interactive arcade minigame powered entirely by custom rasterizers, chained 3×3 transformation matrices, and a custom 3×5 `setPixel()` bitmap font.
* **`ECE4701_Lab_Report.pdf`**: Lab report summarizing the algorithms and visual outputs.

## Build & Run
**Linux:**
```bash
g++ main.cpp -o studio -lGL -lGLU -lglut
g++ bonus_raster_raiders.cpp -o raiders -lGL -lGLU -lglut
