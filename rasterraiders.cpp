
#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cctype>
#include <string>
#include <vector>
#include <algorithm>
#include <iostream>
#include <utility>

typedef std::pair<int, int> P;


void setPixel(int x, int y) { glBegin(GL_POINTS); glVertex2i(x, y); glEnd(); }


const int GW = 40, GH = 30;      // game world grid (each cell = one fat pixel)
const int HW = 200, HH = 150;    // fine grid used only for HUD text

std::string studentID;
int d1, d2, d3;                  // last three digits of the Student ID

int LX0 = 2, LY0 = 3, LX1, LY1;  // laser line (start chosen by us, end by ID)
int CCX = 10, CCY = 10, CR;      // planet (circle) centre and radius
int TRI[3][2] = {{1, 1}, {4, 1}, {2, 3}};  // lab triangle A, B, C
int SF, TX, TY;                  // scale factor s, translate tx (ty = tx)

int winW = 800, winH = 600;
float cellPx = 20.0f;            // screen pixels per world cell

// ----------------------------------------------------------------------------
//  MODULE 1 : LINE ALGORITHMS
// ----------------------------------------------------------------------------
// DDA: step along the longer axis, adding a constant float increment.
std::vector<P> ddaLine(int x0, int y0, int x1, int y1, bool table = false) {
    std::vector<P> out;
    int dx = x1 - x0, dy = y1 - y0;
    int steps = std::max(abs(dx), abs(dy));
    float xi = steps ? dx / (float)steps : 0.0f;
    float yi = steps ? dy / (float)steps : 0.0f;
    float x = (float)x0, y = (float)y0;
    if (table) {
        printf("\n=== DDA LINE (%d,%d) -> (%d,%d)   steps=%d ===\n", x0, y0, x1, y1, steps);
        printf("  i |    x(float)  y(float) | pixel   |  p\n");
        printf("----+----------------------+---------+-----\n");
    }
    for (int i = 0; i <= steps; i++) {
        int rx = (int)floorf(x + 0.5f), ry = (int)floorf(y + 0.5f);
        out.push_back(P(rx, ry));
        if (table) printf("%3d | %9.3f %9.3f | (%2d,%2d) |  -   (DDA has no decision var)\n", i, x, y, rx, ry);
        x += xi; y += yi;
    }
    return out;
}

// Bresenham: integers only. Works in all octants by swapping axes (steep)
// and stepping the minor axis by +/-1 whenever the decision variable p >= 0.
std::vector<P> bresenhamLine(int x0, int y0, int x1, int y1, bool table = false) {
    std::vector<P> out;
    bool steep = abs(y1 - y0) > abs(x1 - x0);
    if (steep) { std::swap(x0, y0); std::swap(x1, y1); }
    if (x0 > x1) { std::swap(x0, x1); std::swap(y0, y1); }
    int dx = x1 - x0, dy = abs(y1 - y0);
    int ystep = (y0 < y1) ? 1 : -1;
    int p = 2 * dy - dx;                       // initial decision variable
    int y = y0, i = 0;
    if (table) {
        printf("\n=== BRESENHAM LINE (%d,%d) -> (%d,%d) ===\n", x0, y0, x1, y1);
        printf("  i |  x   y |   p\n");
        printf("----+--------+------\n");
    }
    for (int x = x0; x <= x1; x++, i++) {
        int px = steep ? y : x, py = steep ? x : y;
        out.push_back(P(px, py));
        if (table) printf("%3d | %2d  %2d | %4d\n", i, px, py, p);
        if (p >= 0) { y += ystep; p += 2 * (dy - dx); }
        else        { p += 2 * dy; }
    }
    return out;
}

// ----------------------------------------------------------------------------
//  MODULE 2 : MIDPOINT CIRCLE (8-way symmetry)
// ----------------------------------------------------------------------------
void plot8(std::vector<P>& o, int cx, int cy, int x, int y) {
    o.push_back(P(cx + x, cy + y)); o.push_back(P(cx - x, cy + y));
    o.push_back(P(cx + x, cy - y)); o.push_back(P(cx - x, cy - y));
    o.push_back(P(cx + y, cy + x)); o.push_back(P(cx - y, cy + x));
    o.push_back(P(cx + y, cy - x)); o.push_back(P(cx - y, cy - x));
}

std::vector<P> midpointCircle(int cx, int cy, int r, bool table = false) {
    std::vector<P> out;
    int x = 0, y = r, p = 1 - r, i = 0;
    if (table) {
        printf("\n=== MIDPOINT CIRCLE centre(%d,%d) r=%d  (1st octant) ===\n", cx, cy, r);
        printf("  i |  x   y |   p\n");
        printf("----+--------+------\n");
    }
    while (x <= y) {
        plot8(out, cx, cy, x, y);
        if (table) printf("%3d | %2d  %2d | %4d\n", i, x, y, p);
        x++; i++;
        if (p < 0) p += 2 * x + 1;
        else { y--; p += 2 * (x - y) + 1; }
    }
    return out;
}

// ----------------------------------------------------------------------------
//  MODULE 3 : 3x3 HOMOGENEOUS MATRICES
// ----------------------------------------------------------------------------
struct Mat3 { float T[3][3]; };

Mat3 mIdentity() {
    Mat3 m = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    return m;
}
Mat3 mMul(const Mat3& a, const Mat3& b) {            // returns a * b
    Mat3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            r.T[i][j] = 0;
            for (int k = 0; k < 3; k++) r.T[i][j] += a.T[i][k] * b.T[k][j];
        }
    return r;
}
Mat3 mTranslate(float tx, float ty) { Mat3 m = mIdentity(); m.T[0][2] = tx; m.T[1][2] = ty; return m; }
Mat3 mScale(float sx, float sy)     { Mat3 m = mIdentity(); m.T[0][0] = sx; m.T[1][1] = sy; return m; }
Mat3 mRotate(float deg) {
    float a = deg * 3.14159265f / 180.0f, c = cosf(a), s = sinf(a);
    Mat3 m = mIdentity();
    m.T[0][0] = c; m.T[0][1] = -s; m.T[1][0] = s; m.T[1][1] = c;
    return m;
}
Mat3 mReflectX() { Mat3 m = mIdentity(); m.T[1][1] = -1; return m; }  // flip over x-axis (y -> -y)
Mat3 mReflectY() { Mat3 m = mIdentity(); m.T[0][0] = -1; return m; }  // flip over y-axis (x -> -x)
Mat3 mShear(float shx, float shy) { Mat3 m = mIdentity(); m.T[0][1] = shx; m.T[1][0] = shy; return m; }

void mApply(const Mat3& m, float x, float y, float& ox, float& oy) {   // [x' y' 1]^T = M [x y 1]^T
    ox = m.T[0][0] * x + m.T[0][1] * y + m.T[0][2];
    oy = m.T[1][0] * x + m.T[1][1] * y + m.T[1][2];
}
void printMat(const char* name, const Mat3& m) {
    printf("%s =\n", name);
    for (int i = 0; i < 3; i++)
        printf("   [ %8.3f %8.3f %8.3f ]\n", m.T[i][0], m.T[i][1], m.T[i][2]);
}

// ----------------------------------------------------------------------------
//  GAME STATE
// ----------------------------------------------------------------------------
enum State { TITLE, PLAY, PROOF, WIN, LOSE };
State state = TITLE;
int ticks = 0;

bool keys[256], sp[256];

struct Ship { float x, y, ang, sc, shear; bool flip; } ship;
float local[3][2];                       // lab triangle re-centred on its centroid
const float SHIP_X0 = 32, SHIP_Y0 = 22;

struct Star { int x, y; bool got; };
const int NSTAR = 5;
std::vector<Star> stars;

int score = 0, lives = 3, invuln = 0, lineMode = 0, proofShow = 3;
bool armed = true, dirtyMat = false;

// hazard maps + cached rasterized shapes
bool planetC[GH][GW], laserC[GH][GW];
std::vector<P> ddaPx, brePx, circPx;

Mat3 shipMatrix() {
    // M = T * R * Shear * Scale * Reflect   (rightmost is applied first)
    Mat3 m = ship.flip ? mReflectY() : mIdentity();
    m = mMul(mScale(ship.sc, ship.sc), m);
    m = mMul(mShear(ship.shear, 0), m);
    m = mMul(mRotate(ship.ang), m);
    m = mMul(mTranslate(ship.x, ship.y), m);
    return m;
}
void printShipMatrix() {
    printf("\n[SHIP] pos=(%.0f,%.0f) angle=%.0f scale=%.1f shear=%.1f flip=%d\n",
           ship.x, ship.y, ship.ang, ship.sc, ship.shear, ship.flip);
    printMat("M = T*R*Sh*S*F", shipMatrix());
}

int rnd(float v) { return (int)floorf(v + 0.5f); }

// Rasterize the ship: edges via Bresenham, interior via edge-function fill.
void shipCells(std::vector<P>& fill, std::vector<P>& edge) {
    Mat3 M = shipMatrix();
    int vx[3], vy[3];
    for (int i = 0; i < 3; i++) {
        float ox, oy; mApply(M, local[i][0], local[i][1], ox, oy);
        vx[i] = rnd(ox); vy[i] = rnd(oy);
    }
    for (int i = 0; i < 3; i++) {
        std::vector<P> e = bresenhamLine(vx[i], vy[i], vx[(i + 1) % 3], vy[(i + 1) % 3]);
        edge.insert(edge.end(), e.begin(), e.end());
    }
    int minx = std::min(vx[0], std::min(vx[1], vx[2])), maxx = std::max(vx[0], std::max(vx[1], vx[2]));
    int miny = std::min(vy[0], std::min(vy[1], vy[2])), maxy = std::max(vy[0], std::max(vy[1], vy[2]));
    for (int y = miny; y <= maxy; y++)
        for (int x = minx; x <= maxx; x++) {
            int w0 = (vx[1] - vx[0]) * (y - vy[0]) - (vy[1] - vy[0]) * (x - vx[0]);
            int w1 = (vx[2] - vx[1]) * (y - vy[1]) - (vy[2] - vy[1]) * (x - vx[1]);
            int w2 = (vx[0] - vx[2]) * (y - vy[2]) - (vy[0] - vy[2]) * (x - vx[2]);
            bool neg = w0 < 0 || w1 < 0 || w2 < 0, pos = w0 > 0 || w1 > 0 || w2 > 0;
            if (!(neg && pos)) fill.push_back(P(x, y));
        }
}

void markCells(bool grid[GH][GW], const std::vector<P>& v) {
    for (size_t i = 0; i < v.size(); i++)
        if (v[i].first >= 0 && v[i].first < GW && v[i].second >= 0 && v[i].second < GH)
            grid[v[i].second][v[i].first] = true;
}

void placeStars() {
    stars.clear();
    srand(d1 * 100 + d2 * 10 + d3 + 7);            // level layout depends on YOUR ID
    int tries = 0;
    while ((int)stars.size() < NSTAR && tries++ < 5000) {
        int x = 3 + rand() % (GW - 6), y = 5 + rand() % (GH - 10);
        bool ok = abs(x - (int)SHIP_X0) + abs(y - (int)SHIP_Y0) > 6;
        for (int dy = -2; dy <= 2 && ok; dy++)
            for (int dx = -2; dx <= 2; dx++) {
                int cx = x + dx, cy = y + dy;
                if (cx < 0 || cy < 0 || cx >= GW || cy >= GH) continue;
                if (planetC[cy][cx] || laserC[cy][cx]) { ok = false; break; }
            }
        for (size_t i = 0; i < stars.size() && ok; i++)
            if (abs(stars[i].x - x) + abs(stars[i].y - y) < 6) ok = false;
        if (ok) { Star s = {x, y, false}; stars.push_back(s); }
    }
}

void resetShipPose() { ship.x = SHIP_X0; ship.y = SHIP_Y0; }
void resetShipAll()  { resetShipPose(); ship.ang = 0; ship.sc = 1.0f; ship.shear = 0; ship.flip = false; }
void newGame() {
    score = 0; lives = 3; invuln = 0;
    resetShipAll(); placeStars(); state = PLAY;
}

// ----------------------------------------------------------------------------
//  TERMINAL OUTPUT (tables + matrices)
// ----------------------------------------------------------------------------
void printProofConsole() {
    Mat3 Tm = mTranslate((float)TX, (float)TY), Sm = mScale((float)SF, (float)SF);
    Mat3 TS = mMul(Tm, Sm), ST = mMul(Sm, Tm);
    printf("\n########## NON-COMMUTATIVE PROOF  (s=%d, tx=ty=%d) ##########\n", SF, TX);
    printMat("T", Tm); printMat("S", Sm);
    printMat("T x S  (scale first, then translate)", TS);
    printMat("S x T  (translate first, then scale)", ST);
    for (int i = 0; i < 3; i++) {
        float a, b, c, d;
        mApply(TS, (float)TRI[i][0], (float)TRI[i][1], a, b);
        mApply(ST, (float)TRI[i][0], (float)TRI[i][1], c, d);
        printf("  %c(%d,%d):  TxS -> (%.0f,%.0f)    SxT -> (%.0f,%.0f)\n",
               'A' + i, TRI[i][0], TRI[i][1], a, b, c, d);
    }
    printf("  => T x S != S x T : translation gets multiplied by s in S x T.\n");
}

void printAllTables() {
    ddaLine(LX0, LY0, LX1, LY1, true);
    bresenhamLine(LX0, LY0, LX1, LY1, true);
    midpointCircle(CCX, CCY, CR, true);
}

void printStartup() {
    printf("=====================================================\n");
    printf(" RASTER RAIDERS  -  Student ID: %s\n", studentID.c_str());
    printf(" d1=%d  d2=%d  d3=%d\n", d1, d2, d3);
    printf(" Line target  = (10+d2, 3+(d3%%4)) = (%d,%d)   start=(%d,%d)\n", LX1, LY1, LX0, LY0);
    printf(" Circle       = centre (10,10), r = 4+(d1%%4) = %d\n", CR);
    printf(" Triangle     = A(1,1) B(4,1) C(2,3)\n");
    printf(" Scale s      = 2+(d1%%2) = %d      Translate tx = 1+(d2%%3) = %d\n", SF, TX);
    printf("=====================================================\n");
    printAllTables();
    printf("\n--- Basic 3x3 matrices (sample values) ---\n");
    printMat("Translate(tx,ty)", mTranslate((float)TX, (float)TY));
    printMat("Rotate(30 deg)", mRotate(30));
    printMat("Scale(s,s)", mScale((float)SF, (float)SF));
    printMat("Reflect (over y-axis)", mReflectY());
    printMat("Reflect (over x-axis)", mReflectX());
    printMat("Shear(0.5, 0)", mShear(0.5f, 0));
    printProofConsole();
}

// ----------------------------------------------------------------------------
//  3x5 PIXEL FONT  (drawn with setPixel)
// ----------------------------------------------------------------------------
#define R5(a, b, c, d, e) a b c d e
const char* glyph(char ch) {
    switch (toupper((unsigned char)ch)) {
    case 'A': return R5(".#.", "#.#", "###", "#.#", "#.#");
    case 'B': return R5("##.", "#.#", "##.", "#.#", "##.");
    case 'C': return R5(".##", "#..", "#..", "#..", ".##");
    case 'D': return R5("##.", "#.#", "#.#", "#.#", "##.");
    case 'E': return R5("###", "#..", "##.", "#..", "###");
    case 'F': return R5("###", "#..", "##.", "#..", "#..");
    case 'G': return R5(".##", "#..", "#.#", "#.#", ".##");
    case 'H': return R5("#.#", "#.#", "###", "#.#", "#.#");
    case 'I': return R5("###", ".#.", ".#.", ".#.", "###");
    case 'J': return R5("..#", "..#", "..#", "#.#", ".#.");
    case 'K': return R5("#.#", "#.#", "##.", "#.#", "#.#");
    case 'L': return R5("#..", "#..", "#..", "#..", "###");
    case 'M': return R5("#.#", "###", "###", "#.#", "#.#");
    case 'N': return R5("##.", "#.#", "#.#", "#.#", "#.#");
    case 'O': return R5(".#.", "#.#", "#.#", "#.#", ".#.");
    case 'P': return R5("##.", "#.#", "##.", "#..", "#..");
    case 'Q': return R5(".#.", "#.#", "#.#", "###", ".##");
    case 'R': return R5("##.", "#.#", "##.", "#.#", "#.#");
    case 'S': return R5(".##", "#..", ".#.", "..#", "##.");
    case 'T': return R5("###", ".#.", ".#.", ".#.", ".#.");
    case 'U': return R5("#.#", "#.#", "#.#", "#.#", "###");
    case 'V': return R5("#.#", "#.#", "#.#", "#.#", ".#.");
    case 'W': return R5("#.#", "#.#", "###", "###", "#.#");
    case 'X': return R5("#.#", "#.#", ".#.", "#.#", "#.#");
    case 'Y': return R5("#.#", "#.#", ".#.", ".#.", ".#.");
    case 'Z': return R5("###", "..#", ".#.", "#..", "###");
    case '0': return R5("###", "#.#", "#.#", "#.#", "###");
    case '1': return R5(".#.", "##.", ".#.", ".#.", "###");
    case '2': return R5("##.", "..#", ".#.", "#..", "###");
    case '3': return R5("##.", "..#", ".#.", "..#", "##.");
    case '4': return R5("#.#", "#.#", "###", "..#", "..#");
    case '5': return R5("###", "#..", "##.", "..#", "##.");
    case '6': return R5(".##", "#..", "###", "#.#", "###");
    case '7': return R5("###", "..#", ".#.", ".#.", ".#.");
    case '8': return R5("###", "#.#", "###", "#.#", "###");
    case '9': return R5("###", "#.#", "###", "..#", "##.");
    case ':': return R5("...", ".#.", "...", ".#.", "...");
    case '-': return R5("...", "...", "###", "...", "...");
    case '/': return R5("..#", "..#", ".#.", "#..", "#..");
    case '.': return R5("...", "...", "...", "...", ".#.");
    case ',': return R5("...", "...", "...", ".#.", "#..");
    case '!': return R5(".#.", ".#.", ".#.", "...", ".#.");
    case '+': return R5("...", ".#.", "###", ".#.", "...");
    case '=': return R5("...", "###", "...", "###", "...");
    case '*': return R5("#.#", ".#.", "###", ".#.", "#.#");
    default:  return R5("...", "...", "...", "...", "...");
    }
}

void drawText(int x, int y, const std::string& s, int sc = 1) {
    for (size_t i = 0; i < s.size(); i++) {
        const char* g = glyph(s[i]);
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 3; c++)
                if (g[r * 3 + c] == '#')
                    for (int dy = 0; dy < sc; dy++)
                        for (int dx = 0; dx < sc; dx++)
                            setPixel(x + (int)i * 4 * sc + c * sc + dx, y + (4 - r) * sc + dy);
    }
}
void fillRect(int x, int y, int w, int h) {
    for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) setPixel(x + i, y + j);
}
void col(float r, float g, float b) { glColor3f(r, g, b); }

// ----------------------------------------------------------------------------
//  PROJECTIONS (gluOrtho2D)
// ----------------------------------------------------------------------------
void projWorld() {
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    gluOrtho2D(-0.5, GW - 0.5, -0.5, GH - 0.5);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glPointSize(ceilf(cellPx));
}
void projHUD() {
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    gluOrtho2D(-0.5, HW - 0.5, -0.5, HH - 0.5);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glPointSize(ceilf(cellPx / 5.0f));
}

// ----------------------------------------------------------------------------
//  DRAWING
// ----------------------------------------------------------------------------
void drawStarfield() {
    projHUD();
    for (int i = 0; i < 70; i++) {
        int x = (i * 73 + 11) % HW, y = (i * 47 + 29) % HH;
        float b = 0.25f + 0.2f * (float)((ticks / 4 + i) % 4);
        col(b, b, b + 0.15f);
        setPixel(x, y);
    }
}

void drawGridDots(int step) {
    col(0.18f, 0.2f, 0.32f);
    for (int y = 0; y < GH; y += step)
        for (int x = 0; x < GW; x += step) setPixel(x, y);
}

void drawPlanet() {
    col(0.08f, 0.16f, 0.42f);
    for (int y = 0; y < GH; y++) for (int x = 0; x < GW; x++) if (planetC[y][x]) setPixel(x, y);
    col(0.3f, 0.9f, 1.0f);
    for (size_t i = 0; i < circPx.size(); i++) setPixel(circPx[i].first, circPx[i].second);
    col(1, 1, 1); setPixel(CCX, CCY);
}

void drawLaser() {
    if (lineMode == 0 || lineMode == 1) {          // DDA = RED
        if (armed) col(1.0f, 0.15f, 0.15f); else col(0.4f, 0.08f, 0.08f);
        for (size_t i = 0; i < ddaPx.size(); i++) setPixel(ddaPx[i].first, ddaPx[i].second);
    }
    if (lineMode == 0 || lineMode == 2) {          // Bresenham = GREEN (drawn on top)
        if (armed) col(0.15f, 1.0f, 0.2f); else col(0.07f, 0.4f, 0.1f);
        for (size_t i = 0; i < brePx.size(); i++) setPixel(brePx[i].first, brePx[i].second);
    }
}

void drawStarsPickups() {
    for (size_t i = 0; i < stars.size(); i++) {
        if (stars[i].got) continue;
        float t = ((ticks / 3 + (int)i) % 2) ? 1.0f : 0.65f;
        col(1.0f * t, 0.9f * t, 0.1f);
        int x = stars[i].x, y = stars[i].y;
        setPixel(x, y); setPixel(x + 1, y); setPixel(x - 1, y); setPixel(x, y + 1); setPixel(x, y - 1);
    }
}

void drawShip() {
    if (invuln > 0 && (ticks % 2)) return;         // blink while invulnerable
    std::vector<P> fill, edge;
    shipCells(fill, edge);
    col(0.15f, 0.45f, 0.95f);
    for (size_t i = 0; i < fill.size(); i++) setPixel(fill[i].first, fill[i].second);
    col(1, 1, 1);
    for (size_t i = 0; i < edge.size(); i++) setPixel(edge[i].first, edge[i].second);
}

void drawWorldScene(bool withShip) {
    projWorld();
    drawGridDots(5);
    drawPlanet();
    drawLaser();
    drawStarsPickups();
    if (withShip) drawShip();
}

void drawPanel(int x, int y, int w, int h) {
    projHUD();
    col(0.02f, 0.02f, 0.08f); fillRect(x, y, w, h);
    col(0.3f, 0.9f, 1.0f);
    for (int i = 0; i < w; i++) { setPixel(x + i, y); setPixel(x + i, y + h - 1); }
    for (int j = 0; j < h; j++) { setPixel(x, y + j); setPixel(x + w - 1, y + j); }
}

void drawTitle() {
    drawWorldScene(false);
    drawPanel(10, 28, 180, 112);
    char b[96];
    col(1.0f, 0.9f, 0.1f); drawText(16, 112, "RASTER RAIDERS", 3);
    col(0.7f, 0.8f, 1.0f); drawText(38, 100, "2D RASTERIZATION AND TRANSFORMS");
    col(1, 1, 1);
    snprintf(b, sizeof b, "PILOT ID %s   D=%d,%d,%d", studentID.c_str(), d1, d2, d3);
    drawText(20, 86, b);
    col(1.0f, 0.3f, 0.3f);
    snprintf(b, sizeof b, "DDA LASER TO %d,%d", LX1, LY1);       drawText(20, 76, b);
    col(0.3f, 1.0f, 0.3f); drawText(20, 68, "BRESENHAM LASER SAME TARGET");
    col(0.3f, 0.9f, 1.0f);
    snprintf(b, sizeof b, "PLANET R=%d   SHIP S=%d  TX=%d", CR, SF, TX); drawText(20, 60, b);
    col(0.8f, 0.8f, 0.8f);
    drawText(20, 50, "GRAB 5 STARS. AVOID PLANET + LASER.");
    drawText(20, 43, "WASD MOVE  QE SPIN  ZX SIZE  F FLIP  H SHEAR");
    if ((ticks / 6) % 2) { col(1, 1, 1); drawText(56, 32, "PRESS ENTER", 2); }
}

void drawPlayHUD() {
    projHUD();
    char b[64];
    col(1, 1, 1);
    snprintf(b, sizeof b, "SCORE %04d", score);              drawText(4, 142, b);
    int got = 0; for (size_t i = 0; i < stars.size(); i++) if (stars[i].got) got++;
    snprintf(b, sizeof b, "STARS %d/%d", got, NSTAR);        drawText(80, 142, b);
    snprintf(b, sizeof b, "LIVES %d", lives);                drawText(158, 142, b);
    if (armed) { col(1, 0.3f, 0.3f); drawText(4, 134, "LASER ARMED"); }
    else       { col(0.5f, 0.5f, 0.5f); drawText(4, 134, "LASER OFF"); }
    col(0.5f, 0.6f, 0.8f);
    drawText(4, 8, "WASD MOVE QE SPIN ZX SIZE F FLIP H SHEAR R RESET");
    drawText(4, 2, "L LASER VIEW  N PROOF T X S  M MATRIX  ESC QUIT");
}

void drawProof() {
    projWorld();
    drawGridDots(1);                                  // full pixel grid
    // axes
    col(0.35f, 0.35f, 0.5f);
    for (int x = 0; x < GW; x++) setPixel(x, 0);
    for (int y = 0; y < GH; y++) setPixel(0, y);

    Mat3 Tm = mTranslate((float)TX, (float)TY), Sm = mScale((float)SF, (float)SF);
    Mat3 TS = mMul(Tm, Sm), ST = mMul(Sm, Tm);
    Mat3 id = mIdentity();
    struct { const Mat3* m; float r, g, b; bool show; } L[3] = {
        {&id, 1, 1, 1, true},
        {&TS, 0.2f, 1, 1, proofShow == 1 || proofShow == 3},
        {&ST, 1, 0.3f, 1, proofShow == 2 || proofShow == 3}};
    char txt[96];
    for (int k = 0; k < 3; k++) {
        if (!L[k].show) continue;
        int vx[3], vy[3];
        for (int i = 0; i < 3; i++) {
            float ox, oy; mApply(*L[k].m, (float)TRI[i][0], (float)TRI[i][1], ox, oy);
            vx[i] = rnd(ox); vy[i] = rnd(oy);
        }
        col(L[k].r, L[k].g, L[k].b);
        for (int i = 0; i < 3; i++) {
            std::vector<P> e = bresenhamLine(vx[i], vy[i], vx[(i + 1) % 3], vy[(i + 1) % 3]);
            for (size_t j = 0; j < e.size(); j++) setPixel(e[j].first, e[j].second);
        }
    }
    projHUD();
    col(1, 0.9f, 0.1f); drawText(4, 142, "MATRIX ORDER PROOF:  T X S != S X T");
    col(1, 1, 1);
    snprintf(txt, sizeof txt, "WHITE = ORIGINAL   S=%d  TX=TY=%d", SF, TX); drawText(4, 134, txt);
    float a, b;
    if (proofShow != 2) {
        col(0.2f, 1, 1); std::string s = "CYAN  T X S:";
        for (int i = 0; i < 3; i++) { mApply(TS, (float)TRI[i][0], (float)TRI[i][1], a, b);
            snprintf(txt, sizeof txt, " %c%d,%d", 'A' + i, rnd(a), rnd(b)); s += txt; }
        drawText(4, 126, s);
        col(0.2f, 1, 1); drawText(4, 118, "SCALE FIRST, THEN SHIFT");
    }
    if (proofShow != 1) {
        col(1, 0.3f, 1); std::string s = "PINK  S X T:";
        for (int i = 0; i < 3; i++) { mApply(ST, (float)TRI[i][0], (float)TRI[i][1], a, b);
            snprintf(txt, sizeof txt, " %c%d,%d", 'A' + i, rnd(a), rnd(b)); s += txt; }
        drawText(4, 110, s);
        col(1, 0.3f, 1); drawText(4, 102, "SHIFT FIRST, THEN SCALE");
    }
    col(0.5f, 0.6f, 0.8f);
    const char* names[] = {"", "T X S ONLY", "S X T ONLY", "BOTH"};
    snprintf(txt, sizeof txt, "VIEW: %s    N = NEXT VIEW / BACK TO GAME", names[proofShow]);
    drawText(4, 2, txt);
}

void drawEndScreen(bool won) {
    drawWorldScene(true);
    drawPanel(30, 55, 140, 40);
    char b[64];
    if (won) { col(0.3f, 1, 0.3f); drawText(40, 78, "MISSION COMPLETE!", 2); }
    else     { col(1, 0.3f, 0.3f); drawText(56, 78, "GAME OVER", 2); }
    col(1, 1, 1);
    snprintf(b, sizeof b, "SCORE %04d    PRESS ENTER", score); drawText(52, 62, b);
}

void display() {
    glClearColor(0.02f, 0.02f, 0.07f, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    float cell = cellPx;
    int vw = (int)(cell * GW), vh = (int)(cell * GH);
    glViewport((winW - vw) / 2, (winH - vh) / 2, vw, vh);
    drawStarfield();
    switch (state) {
    case TITLE: drawTitle(); break;
    case PLAY:  drawWorldScene(true); drawPlayHUD(); break;
    case PROOF: drawProof(); break;
    case WIN:   drawEndScreen(true); break;
    case LOSE:  drawEndScreen(false); break;
    }
    glutSwapBuffers();
}

void reshape(int w, int h) {
    winW = w; winH = h;
    cellPx = std::min(w / (float)GW, h / (float)GH);
    glViewport((w - (int)(cellPx * GW)) / 2, (h - (int)(cellPx * GH)) / 2, (int)(cellPx * GW), (int)(cellPx * GH));
}

// ----------------------------------------------------------------------------
//  GAME LOGIC
// ----------------------------------------------------------------------------
void updateGame() {
    float dx = 0, dy = 0;
    if (keys['a'] || sp[GLUT_KEY_LEFT])  dx -= 1;
    if (keys['d'] || sp[GLUT_KEY_RIGHT]) dx += 1;
    if (keys['w'] || sp[GLUT_KEY_UP])    dy += 1;
    if (keys['s'] || sp[GLUT_KEY_DOWN])  dy -= 1;
    if (dx || dy) {
        ship.x = std::max(1.0f, std::min((float)GW - 2, ship.x + dx));
        ship.y = std::max(4.0f, std::min((float)GH - 4, ship.y + dy));
        dirtyMat = true;
    }
    if (keys['q']) { ship.ang += 15; dirtyMat = true; }
    if (keys['e']) { ship.ang -= 15; dirtyMat = true; }
    if (keys['z']) { ship.sc = std::min(2.5f, ship.sc + 0.1f); dirtyMat = true; }
    if (keys['x']) { ship.sc = std::max(0.6f, ship.sc - 0.1f); dirtyMat = true; }
    if (dirtyMat && ticks % 6 == 0) { printShipMatrix(); dirtyMat = false; }

    armed = (ticks % 50) < 30;
    if (invuln > 0) invuln--;

    std::vector<P> fill, edge;
    shipCells(fill, edge);
    fill.insert(fill.end(), edge.begin(), edge.end());
    bool hit = false;
    for (size_t i = 0; i < fill.size(); i++) {
        int x = fill[i].first, y = fill[i].second;
        if (x < 0 || y < 0 || x >= GW || y >= GH) continue;
        if (planetC[y][x] || (armed && laserC[y][x])) hit = true;
        for (size_t k = 0; k < stars.size(); k++)
            if (!stars[k].got && abs(stars[k].x - x) + abs(stars[k].y - y) <= 1) {
                stars[k].got = true; score += 100;
                printf("[GAME] Star collected! score=%d\n", score);
            }
    }
    if (hit && invuln == 0) {
        lives--; invuln = 20; resetShipPose();
        printf("[GAME] OUCH! lives=%d\n", lives);
        if (lives <= 0) state = LOSE;
    }
    int got = 0; for (size_t k = 0; k < stars.size(); k++) if (stars[k].got) got++;
    if (got == (int)stars.size() && state == PLAY) { score += lives * 200; state = WIN; }
}

void tick(int) {
    ticks++;
    if (state == PLAY) updateGame();
    glutPostRedisplay();
    glutTimerFunc(90, tick, 0);
}

// ----------------------------------------------------------------------------
//  INPUT
// ----------------------------------------------------------------------------
void keyboard(unsigned char k, int, int) {
    if (k == 27) exit(0);
    unsigned char c = (unsigned char)tolower(k);
    keys[c] = true;
    if (c == 't') { printAllTables(); return; }
    if (k == 13 || k == ' ') {
        if (state == TITLE || state == WIN || state == LOSE) { newGame(); return; }
    }
    if (state == PLAY) {
        if (c == 'f') { ship.flip = !ship.flip; printShipMatrix(); }
        else if (c == 'h') { ship.shear = (ship.shear == 0) ? 0.5f : 0; printShipMatrix(); }
        else if (c == 'r') { resetShipAll(); printShipMatrix(); }
        else if (c == 'm') printShipMatrix();
        else if (c == 'l') lineMode = (lineMode + 1) % 3;
        else if (c == 'n') { state = PROOF; proofShow = 3; printProofConsole(); }
    } else if (state == PROOF) {
        if (c == 'n') {
            if (proofShow == 3) proofShow = 1;
            else if (proofShow == 1) proofShow = 2;
            else state = PLAY;
        }
    }
}
void keyboardUp(unsigned char k, int, int) { keys[(unsigned char)tolower(k)] = false; }
void special(int k, int, int)   { if (k >= 0 && k < 256) sp[k] = true; }
void specialUp(int k, int, int) { if (k >= 0 && k < 256) sp[k] = false; }

// ----------------------------------------------------------------------------
//  SETUP + MAIN
// ----------------------------------------------------------------------------
bool parseID(const std::string& raw) {
    std::string digits;
    for (size_t i = 0; i < raw.size(); i++) if (isdigit((unsigned char)raw[i])) digits += raw[i];
    if (digits.size() < 3) return false;
    studentID = raw;
    size_t n = digits.size();
    d1 = digits[n - 3] - '0'; d2 = digits[n - 2] - '0'; d3 = digits[n - 1] - '0';
    return true;
}

void initWorld() {
    LX1 = 10 + d2;  LY1 = 3 + (d3 % 4);
    CR  = 4 + (d1 % 4);
    SF  = 2 + (d1 % 2);
    TX  = 1 + (d2 % 3);  TY = TX;

    float gx = 0, gy = 0;                                  // centroid of lab triangle
    for (int i = 0; i < 3; i++) { gx += TRI[i][0] / 3.0f; gy += TRI[i][1] / 3.0f; }
    for (int i = 0; i < 3; i++) { local[i][0] = TRI[i][0] - gx; local[i][1] = TRI[i][1] - gy; }

    ddaPx  = ddaLine(LX0, LY0, LX1, LY1);
    brePx  = bresenhamLine(LX0, LY0, LX1, LY1);
    circPx = midpointCircle(CCX, CCY, CR);
    markCells(laserC, ddaPx); markCells(laserC, brePx);
    for (int y = 0; y < GH; y++) for (int x = 0; x < GW; x++)
        if ((x - CCX) * (x - CCX) + (y - CCY) * (y - CCY) <= CR * CR) planetC[y][x] = true;

    resetShipAll();
    placeStars();
}

int main(int argc, char** argv) {
    if (argc > 1 && argv[1][0] != '-') parseID(argv[1]);
    while (studentID.empty()) {
        std::string line;
        std::cout << "Enter your Student ID (last 3 digits are used): ";
        if (!std::getline(std::cin, line)) { parseID("000123"); break; }
        if (!parseID(line)) std::cout << "  Need at least 3 digits, try again.\n";
    }
    initWorld();
    printStartup();

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(winW, winH);
    std::string title = "ECE4701 Lab - Student ID: " + studentID + " - RASTER RAIDERS";
    glutCreateWindow(title.c_str());
    glutIgnoreKeyRepeat(1);
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyboard);
    glutKeyboardUpFunc(keyboardUp);
    glutSpecialFunc(special);
    glutSpecialUpFunc(specialUp);
    glutTimerFunc(90, tick, 0);
    glutMainLoop();
    return 0;
}
