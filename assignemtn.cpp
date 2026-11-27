
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstdarg>
#include <cstring>
#include <algorithm>
#include <string>
#include <vector>
#include <iostream>
#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif

// ============================================================ globals
std::string studentID;
int d1 = 0, d2 = 0, d3 = 0;
int lineEndX, lineEndY;                 // (10 + d2, 3 + d3 % 4)
const int cx0 = 10, cy0 = 10;           // circle centre
int radius;                             // 4 + d1 % 4
int scaleS, transTx;                    // 2 + d1 % 2 , 1 + d2 % 3

const int   WIN_W = 1060, WIN_H = 680;
const int   PANEL_MIN = 300;            // side-panel width (pixels)
const float WMIN = -5.0f, WMAX = 23.0f; // world range shown by gluOrtho2D

float cellPx = 20;                      // pixels per world unit
int   winW = WIN_W, winH = WIN_H, gridPx = WIN_H, panelPx = 380;

void* FONT_S = GLUT_BITMAP_8_BY_13;
void* FONT_T = GLUT_BITMAP_HELVETICA_18;

// ============================================================ the ONLY drawing routine
void setPixel(int x, int y) { glBegin(GL_POINTS); glVertex2i(x, y); glEnd(); }

int roundi(float v) { return (int)floorf(v + 0.5f); }
void setSize(float frac) { glPointSize(cellPx * frac); }

std::string fmtNum(float v) {
    char b[32];
    if (std::fabs(v - roundi(v)) < 0.005f) snprintf(b, 32, "%d", roundi(v));
    else snprintf(b, 32, "%.1f", v);
    return b;
}

// ============================================================ 1. LINE ALGORITHMS
struct Step { int i; float xf, yf; int x, y, p; };

void ddaLine(int x0, int y0, int x1, int y1, bool draw, bool verbose, std::vector<Step>* rec = nullptr) {
    int dx = x1 - x0, dy = y1 - y0;
    int steps = abs(dx) > abs(dy) ? abs(dx) : abs(dy);
    float xinc = steps ? (float)dx / steps : 0, yinc = steps ? (float)dy / steps : 0;
    float x = (float)x0, y = (float)y0;
    if (verbose) {
        printf("\n=== DDA line (%d,%d) -> (%d,%d), steps=%d ===\n", x0, y0, x1, y1, steps);
        printf("%4s %9s %9s %6s %6s %6s\n", "i", "x(float)", "y(float)", "xr", "yr", "p");
    }
    for (int i = 0; i <= steps; i++) {
        if (draw) setPixel(roundi(x), roundi(y));
        if (rec) rec->push_back({ i, x, y, roundi(x), roundi(y), 0 });
        if (verbose) printf("%4d %9.3f %9.3f %6d %6d %6s\n", i, x, y, roundi(x), roundi(y), "n/a");
        x += xinc; y += yinc;
    }
}

// integer-only Bresenham, all octants
void bresenhamLine(int x0, int y0, int x1, int y1, bool draw, bool verbose, std::vector<Step>* rec = nullptr) {
    int dx = abs(x1 - x0), dy = abs(y1 - y0);
    int sx = (x1 >= x0) ? 1 : -1, sy = (y1 >= y0) ? 1 : -1;
    bool steep = dy > dx;
    if (steep) { int t = dx; dx = dy; dy = t; }
    int p = 2 * dy - dx;
    int x = x0, y = y0;
    if (verbose) {
        printf("\n=== Bresenham line (%d,%d) -> (%d,%d) ===\n", x0, y0, x1, y1);
        printf("%4s %6s %6s %8s\n", "i", "x", "y", "p");
    }
    for (int i = 0; i <= dx; i++) {
        if (draw) setPixel(x, y);
        if (rec) rec->push_back({ i, (float)x, (float)y, x, y, p });
        if (verbose) printf("%4d %6d %6d %8d\n", i, x, y, p);
        if (p >= 0) { if (steep) x += sx; else y += sy; p -= 2 * dx; }
        if (steep) y += sy; else x += sx;
        p += 2 * dy;
    }
}

// ============================================================ 2. MIDPOINT CIRCLE
struct CStep { int k, x, y, p; };

void plot8(int xc, int yc, int x, int y) {
    setPixel(xc + x, yc + y); setPixel(xc - x, yc + y);
    setPixel(xc + x, yc - y); setPixel(xc - x, yc - y);
    setPixel(xc + y, yc + x); setPixel(xc - y, yc + x);
    setPixel(xc + y, yc - x); setPixel(xc - y, yc - x);
}

void midpointCircle(int xc, int yc, int r, bool draw, bool verbose, std::vector<CStep>* rec = nullptr) {
    int x = 0, y = r, p = 1 - r, k = 0;
    if (verbose) {
        printf("\n=== Midpoint circle centre (%d,%d) r=%d : 1st octant ===\n", xc, yc, r);
        printf("%4s %6s %6s %8s\n", "k", "x", "y", "p");
    }
    while (x <= y) {
        if (draw) plot8(xc, yc, x, y);
        if (rec) rec->push_back({ k, x, y, p });
        if (verbose) printf("%4d %6d %6d %8d\n", k, x, y, p);
        if (p < 0) p += 2 * x + 3;
        else { p += 2 * (x - y) + 5; y--; }
        x++; k++;
    }
}

// ============================================================ 3. MATRICES
struct Mat3 { float T[3][3]; };

Mat3 identity() { Mat3 m = { { { 1,0,0 },{ 0,1,0 },{ 0,0,1 } } }; return m; }
Mat3 translateM(float tx, float ty) { Mat3 m = identity(); m.T[0][2] = tx; m.T[1][2] = ty; return m; }
Mat3 scaleM(float sx, float sy) { Mat3 m = identity(); m.T[0][0] = sx; m.T[1][1] = sy; return m; }
Mat3 rotateM(float deg) {
    float a = deg * 3.14159265f / 180.0f;
    Mat3 m = identity();
    m.T[0][0] = cosf(a); m.T[0][1] = -sinf(a);
    m.T[1][0] = sinf(a); m.T[1][1] = cosf(a);
    return m;
}
Mat3 reflectYeqX() { Mat3 m = { { { 0,1,0 },{ 1,0,0 },{ 0,0,1 } } }; return m; }
Mat3 reflectXAxis() { Mat3 m = identity(); m.T[1][1] = -1; return m; }
Mat3 reflectYAxis() { Mat3 m = identity(); m.T[0][0] = -1; return m; }
Mat3 shearM(float shx, float shy) { Mat3 m = identity(); m.T[0][1] = shx; m.T[1][0] = shy; return m; }

Mat3 mul(const Mat3& A, const Mat3& B) {                // C = A x B
    Mat3 C;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            C.T[i][j] = 0;
            for (int k = 0; k < 3; k++) C.T[i][j] += A.T[i][k] * B.T[k][j];
        }
    return C;
}
void applyM(const Mat3& M, float x, float y, float& ox, float& oy) {
    ox = M.T[0][0] * x + M.T[0][1] * y + M.T[0][2];
    oy = M.T[1][0] * x + M.T[1][1] * y + M.T[1][2];
}
void printMat(const char* name, const Mat3& M) {
    printf("\n%s =\n", name);
    for (int i = 0; i < 3; i++) printf("  [ %8.3f %8.3f %8.3f ]\n", M.T[i][0], M.T[i][1], M.T[i][2]);
    fflush(stdout);
}

const float TRI[3][2] = { { 1,1 },{ 4,1 },{ 2,3 } };

Mat3 TS() { return mul(translateM((float)transTx, 0), scaleM((float)scaleS, (float)scaleS)); } // scale first, then translate
Mat3 ST() { return mul(scaleM((float)scaleS, (float)scaleS), translateM((float)transTx, 0)); } // translate first, then scale

enum Mode { M_TRANSLATE = 0, M_ROTATE, M_SCALE, M_REFLECT, M_SHEAR, M_COMPARE };
Mode mode = M_TRANSLATE;
int reflectKind = 0;                                    // 0: y=x   1: x-axis   2: y-axis
const char* reflectName[3] = { "y = x", "x-axis", "y-axis" };

Mat3 currentMat() {
    switch (mode) {
    case M_TRANSLATE: return translateM((float)transTx, 0);
    case M_ROTATE:    return rotateM(45);
    case M_SCALE:     return scaleM((float)scaleS, (float)scaleS);
    case M_REFLECT:   return reflectKind == 0 ? reflectYeqX() : reflectKind == 1 ? reflectXAxis() : reflectYAxis();
    case M_SHEAR:     return shearM(0.5f, 0);
    default:          return identity();
    }
}

// ============================================================ text + tile helpers
void text(void* font, float x, float y, const char* fmt, ...) {
    char buf[256]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    glRasterPos2f(x, y);
    for (char* c = buf; *c; c++) glutBitmapCharacter(font, *c);
}
void tline(float& y, float x, const char* fmt, ...) {  // one text line, then move down
    char buf[256]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    glRasterPos2f(x, y);
    for (char* c = buf; *c; c++) glutBitmapCharacter(FONT_S, *c);
    y -= 16;
}
// solid rectangle made of setPixel tiles (panel / button drawing, pixel coordinates)
void fillRect(int x, int y, int w, int h, int step) {
    glPointSize((float)step);
    for (int yy = y; yy < y + h; yy += step)
        for (int xx = x; xx < x + w; xx += step) setPixel(xx + step / 2, yy + step / 2);
}
void rectOutline(int x, int y, int w, int h, int t) {
    fillRect(x, y, w, t, t); fillRect(x, y + h - t, w, t, t);
    fillRect(x, y, t, h, t); fillRect(x + w - t, y, t, h, t);
}
void swatch(float x, float y, float r, float g, float b) { glColor3f(r, g, b); fillRect((int)x, (int)y - 2, 12, 12, 4); }

// ============================================================ frame layout
void layout() {
    winW = glutGet(GLUT_WINDOW_WIDTH); winH = glutGet(GLUT_WINDOW_HEIGHT);
    gridPx = std::min(winH, winW - PANEL_MIN);
    if (gridPx < 200) gridPx = 200;
    panelPx = std::max(winW - gridPx, 1);
    cellPx = gridPx / (WMAX - WMIN);
}
void beginWorld() {
    layout();
    glClearColor(0.06f, 0.06f, 0.09f, 1); glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_SCISSOR_TEST); glScissor(gridPx, 0, panelPx, winH);
    glClearColor(0.11f, 0.12f, 0.17f, 1); glClear(GL_COLOR_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);
    glViewport(0, 0, gridPx, gridPx);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    gluOrtho2D(WMIN, WMAX, WMIN, WMAX);                 // world grid
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
}
void beginPanel() {
    glViewport(gridPx, 0, panelPx, winH);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    gluOrtho2D(0, panelPx, 0, winH);                    // pixel coordinates
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
}

// ============================================================ hover (coordinate read-out)
struct Hover { bool in; int sx, sy; };
const int NWIN = 3;
int   winId[NWIN];
Hover hov[NWIN];
int winIndex() { int id = glutGetWindow(); for (int i = 0; i < NWIN; i++) if (winId[i] == id) return i; return 0; }

void onMove(int x, int y) {
    int i = winIndex(); layout();
    int py = winH - y;
    if (x < gridPx && py < gridPx) {
        hov[i].in = true;
        hov[i].sx = roundi(WMIN + x / cellPx);
        hov[i].sy = roundi(WMIN + py / cellPx);
    }
    else hov[i].in = false;
    glutPostRedisplay();
}
void onEntry(int state) { if (state == GLUT_LEFT) { hov[winIndex()].in = false; glutPostRedisplay(); } }

// ============================================================ grid with numbered axes
void drawGrid(int idx) {
    glColor3f(0.22f, 0.23f, 0.30f); glPointSize(2);
    for (int x = (int)WMIN; x <= (int)WMAX; x++)
        for (int y = (int)WMIN; y <= (int)WMAX; y++) setPixel(x, y);
    glColor3f(0.42f, 0.44f, 0.55f); glPointSize(4);                  // major dots every 5
    for (int x = -5; x <= 20; x += 5) for (int y = -5; y <= 20; y += 5) setPixel(x, y);
    glColor3f(0.65f, 0.65f, 0.75f); setSize(0.28f);                  // axes
    for (int i = (int)WMIN; i <= (int)WMAX; i++) { setPixel(i, 0); setPixel(0, i); }

    glColor3f(0.75f, 0.77f, 0.85f);                                  // numbers
    for (int v = (int)WMIN; v <= (int)WMAX; v++) {
        if (v % 2 != 0) continue;
        char b[8]; snprintf(b, 8, "%d", v); int len = (int)strlen(b);
        text(FONT_S, v - 0.17f * len, WMIN + 0.35f, "%s", b);        // bottom axis
        if (v != -4) text(FONT_S, WMIN + 0.2f, v - 0.2f, "%s", b);   // left axis
    }
    glColor3f(1.0f, 0.85f, 0.3f);
    text(FONT_S, WMAX - 0.8f, 0.4f, "x"); text(FONT_S, 0.4f, WMAX - 0.8f, "y");

    if (hov[idx].in) { glColor3f(1, 1, 1); setSize(0.2f); setPixel(hov[idx].sx, hov[idx].sy); }
}

void panelFooter(int idx) {
    beginPanel();
    glColor3f(0.55f, 0.95f, 0.6f);
    if (hov[idx].in) text(FONT_S, 15, 34, "Cursor: (%d, %d)", hov[idx].sx, hov[idx].sy);
    else             text(FONT_S, 15, 34, "Cursor: hover over the grid");
    glColor3f(0.55f, 0.58f, 0.7f);
    text(FONT_S, 15, 14, "ID %s  (d1=%d d2=%d d3=%d)", studentID.c_str(), d1, d2, d3);
}

// ============================================================ WINDOW 1 : LINES
void displayLines() {
    beginWorld(); drawGrid(0);
    std::vector<Step> dd, br;
    glColor3f(0.95f, 0.25f, 0.25f); setSize(0.72f);  ddaLine(0, 0, lineEndX, lineEndY, true, false, &dd);
    glColor3f(0.2f, 1.0f, 0.4f);    setSize(0.38f);  bresenhamLine(0, 0, lineEndX, lineEndY, true, false, &br);
    glColor3f(1, 1, 1); setSize(0.5f); setPixel(0, 0); setPixel(lineEndX, lineEndY);
    text(FONT_S, 0.4f, -0.9f, "Start (0,0)");
    text(FONT_S, lineEndX - 2.0f, lineEndY + 0.8f, "End (%d,%d)", lineEndX, lineEndY);

    int diff = 0, n = (int)std::min(dd.size(), br.size());
    for (int i = 0; i < n; i++) if (dd[i].y != br[i].y || dd[i].x != br[i].x) diff++;
    int dx = lineEndX, dy = lineEndY;

    beginPanel();
    float y = winH - 30;
    glColor3f(1.0f, 0.85f, 0.3f); text(FONT_T, 15, y, "1. Line Rasterization"); y -= 26;
    glColor3f(0.88f, 0.9f, 0.95f);
    tline(y, 15, "Line (0,0) -> (%d,%d)", lineEndX, lineEndY);
    tline(y, 15, "dx = %d   dy = %d   slope = %.3f", dx, dy, dx ? (float)dy / dx : 0.f);
    tline(y, 15, "Steps = %d    p0 = 2dy - dx = %d", (int)dd.size() - 1, 2 * dy - dx);
    tline(y, 15, "Pixels where DDA != Bresenham: %d", diff);
    y -= 6;
    swatch(15, y, 0.95f, 0.25f, 0.25f); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "DDA: float step, round each y"); y -= 16;
    swatch(15, y, 0.2f, 1.0f, 0.4f);    glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "Bresenham: integers only"); y -= 20;
    glColor3f(0.6f, 0.75f, 1.0f);
    tline(y, 15, "Bresenham: p<0 -> y same, p += 2dy");
    tline(y, 15, "           p>=0 -> y+1,  p += 2dy-2dx");
    y -= 8;
    glColor3f(1.0f, 0.85f, 0.3f);
    tline(y, 15, "%3s %3s %7s %6s %5s", "i", "x", "DDA y", "Bres y", "p");
    for (int i = 0; i < n; i++) {
        if (y < 60) { glColor3f(0.7f, 0.7f, 0.7f); tline(y, 15, "..."); break; }
        bool same = dd[i].y == br[i].y;
        if (same) glColor3f(0.85f, 0.88f, 0.95f); else glColor3f(1.0f, 0.55f, 0.3f);
        tline(y, 15, "%3d %3d %7.2f %6d %5d", i, br[i].x, dd[i].yf, br[i].y, br[i].p);
    }
    panelFooter(0);
    glutSwapBuffers();
}

// ============================================================ WINDOW 2 : CIRCLE
void displayCircle() {
    beginWorld(); drawGrid(1);
    std::vector<CStep> rec;
    glColor3f(1.0f, 0.9f, 0.2f); setSize(0.62f); midpointCircle(cx0, cy0, radius, true, false, &rec);   // 8-way symmetric
    glColor3f(1.0f, 0.45f, 0.1f); setSize(0.36f);                                                      // first octant on top
    for (size_t i = 0; i < rec.size(); i++) setPixel(cx0 + rec[i].x, cy0 + rec[i].y);
    glColor3f(1, 1, 1); setSize(0.36f); setPixel(cx0, cy0);
    text(FONT_S, cx0 + 0.5f, cy0 - 0.9f, "Centre (%d,%d)", cx0, cy0);
    text(FONT_S, cx0 + 0.6f, cy0 + radius + 0.6f, "Start (%d,%d)", cx0, cy0 + radius);

    beginPanel();
    float y = winH - 30;
    glColor3f(1.0f, 0.85f, 0.3f); text(FONT_T, 15, y, "2. Midpoint Circle"); y -= 26;
    glColor3f(0.88f, 0.9f, 0.95f);
    tline(y, 15, "Centre (%d,%d)    r = %d", cx0, cy0, radius);
    tline(y, 15, "Start (x,y) = (0,r) = (0,%d)", radius);
    tline(y, 15, "p0 = 1 - r = %d", 1 - radius);
    y -= 6;
    swatch(15, y, 1.0f, 0.45f, 0.1f); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "1st octant (computed)"); y -= 16;
    swatch(15, y, 1.0f, 0.9f, 0.2f);  glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "7 mirrored copies"); y -= 20;
    glColor3f(0.6f, 0.75f, 1.0f);
    tline(y, 15, "p<0  -> x++, p += 2x+3");
    tline(y, 15, "p>=0 -> x++, y--, p += 2(x-y)+5");
    tline(y, 15, "Symmetry: (x,y) gives 8 pixels");
    tline(y, 15, "(+-x,+-y) and (+-y,+-x)");
    y -= 8;
    glColor3f(1.0f, 0.85f, 0.3f);
    tline(y, 15, "%3s %3s %3s %5s   %s", "k", "x", "y", "p", "pixel");
    for (size_t i = 0; i < rec.size(); i++) {
        glColor3f(0.85f, 0.88f, 0.95f);
        tline(y, 15, "%3d %3d %3d %5d   (%d,%d)", rec[i].k, rec[i].x, rec[i].y, rec[i].p, cx0 + rec[i].x, cy0 + rec[i].y);
    }
    panelFooter(1);
    glutSwapBuffers();
}

// ============================================================ WINDOW 3 : MATRIX TRANSFORMS
struct Btn { int x, y, w, h; };
Btn btnRect(int i) { Btn b; b.x = 15 + (i % 2) * 180; b.y = winH - 135 - (i / 2) * 42; b.w = 165; b.h = 30; return b; }
std::string btnLabel(int i) {
    switch (i) {
    case 0: return "Translate";
    case 1: return "Rotate 45 deg";
    case 2: return "Scale";
    case 3: return std::string("Reflect ") + reflectName[reflectKind];
    case 4: return "Shear";
    default: return "T x S  vs  S x T";
    }
}

void selectMode(int i) {
    if (i == 3 && mode == M_REFLECT) reflectKind = (reflectKind + 1) % 3;   // click again = next mirror line
    mode = (Mode)i;
    if (mode == M_COMPARE) { printMat("T x S (scale first, then translate)", TS()); printMat("S x T (translate first, then scale)", ST()); }
    else printMat(btnLabel(i).c_str(), currentMat());
    glutPostRedisplay();
}

void onMouse(int button, int state, int x, int y) {
    if (button != GLUT_LEFT_BUTTON || state != GLUT_DOWN) return;
    layout();
    int px = x - gridPx, py = winH - y;
    for (int i = 0; i < 6; i++) {
        Btn b = btnRect(i);
        if (px >= b.x && px < b.x + b.w && py >= b.y && py < b.y + b.h) { selectMode(i); return; }
    }
}

void drawButton(int i) {
    Btn b = btnRect(i); bool on = (i == (int)mode);
    if (on) glColor3f(0.13f, 0.42f, 0.85f); else glColor3f(0.20f, 0.22f, 0.30f);
    fillRect(b.x, b.y, b.w, b.h, 5);
    if (on) glColor3f(0.7f, 0.85f, 1.0f); else glColor3f(0.45f, 0.48f, 0.6f);
    rectOutline(b.x, b.y, b.w, b.h, 2);
    glColor3f(1, 1, 1);
    text(FONT_S, b.x + 12, b.y + 10, "%s", btnLabel(i).c_str());
}

// ---- triangle drawing with collision-free labels
struct Rect { float x0, y0, x1, y1; };
bool hit(const Rect& a, const Rect& b) { return a.x0 < b.x1 && a.x1 > b.x0 && a.y0 < b.y1 && a.y1 > b.y0; }

struct TriDraw {
    Mat3 M; float r, g, b; const char* suffix; float edgeSz, vertSz;
    int px[3], py[3]; float fx[3], fy[3];
};
int g_labelFallback = 0;                                // labels that could not avoid an overlap (should stay 0)

void triGeom(TriDraw& t) {
    for (int i = 0; i < 3; i++) {
        applyM(t.M, TRI[i][0], TRI[i][1], t.fx[i], t.fy[i]);
        t.px[i] = roundi(t.fx[i]); t.py[i] = roundi(t.fy[i]);
    }
}
// edges drawn with Bresenham through setPixel; the cells used are remembered so labels can avoid them
void triDraw(const TriDraw& t, std::vector<std::pair<int, int> >& occ) {
    glColor3f(t.r, t.g, t.b); setSize(t.edgeSz);
    for (int i = 0; i < 3; i++) {
        int j = (i + 1) % 3; std::vector<Step> rc;
        bresenhamLine(t.px[i], t.py[i], t.px[j], t.py[j], true, false, &rc);
        for (size_t k = 0; k < rc.size(); k++) occ.push_back(std::make_pair(rc[k].x, rc[k].y));
    }
    setSize(t.vertSz);
    for (int i = 0; i < 3; i++) setPixel(t.px[i], t.py[i]);
}
void placeLabels(const TriDraw& t, const std::vector<std::pair<int, int> >& occ, std::vector<Rect>& placed) {
    const float dist[4] = { 1.0f, 1.7f, 2.5f, 3.5f };
    for (int i = 0; i < 3; i++) {
        char lab[64];
        snprintf(lab, sizeof lab, "%c%s(%s,%s)", 'A' + i, t.suffix, fmtNum(t.fx[i]).c_str(), fmtNum(t.fy[i]).c_str());
        float w = 8.0f * (float)strlen(lab) / cellPx, h = 11.0f / cellPx;
        float vx = (float)t.px[i], vy = (float)t.py[i];
        bool found = false, haveFb = false; float bx = vx + 0.7f, by = vy + 0.5f, fbx = bx, fby = by;
        for (int k = 0; k < 4 && !found; k++) {
            float m = dist[k];
            float cand[6][2] = { { vx + 0.7f * m, vy + 0.5f * m },{ vx + 0.7f * m, vy - 1.1f * m },
                                 { vx - 0.7f * m - w, vy + 0.5f * m },{ vx - 0.7f * m - w, vy - 1.1f * m },
                                 { vx - w / 2, vy + 0.9f * m + 0.2f },{ vx - w / 2, vy - 1.3f * m } };
            for (int d = 0; d < 6 && !found; d++) {
                Rect r = { cand[d][0], cand[d][1] - 0.15f, cand[d][0] + w, cand[d][1] + h };
                if (r.x0 < WMIN + 1.0f || r.y0 < WMIN + 1.0f || r.x1 > WMAX - 0.15f || r.y1 > WMAX - 0.15f) continue;
                if (!haveFb) { haveFb = true; fbx = cand[d][0]; fby = cand[d][1]; }
                bool bad = false;
                for (size_t q = 0; q < placed.size() && !bad; q++) if (hit(r, placed[q])) bad = true;
                for (size_t q = 0; q < occ.size() && !bad; q++) {
                    Rect c = { occ[q].first - 0.5f, occ[q].second - 0.5f, occ[q].first + 0.5f, occ[q].second + 0.5f };
                    if (hit(r, c)) bad = true;
                }
                if (!bad) { found = true; bx = cand[d][0]; by = cand[d][1]; }
            }
        }
        if (!found) { bx = fbx; by = fby; g_labelFallback++; }
        glColor3f(t.r, t.g, t.b);
        text(FONT_S, bx, by, "%s", lab);
        Rect r = { bx, by - 0.15f, bx + w, by + h }; placed.push_back(r);
    }
}

void matRow(float x, float y, const Mat3& M, int r) {
    text(FONT_S, x, y, "[%6.2f%6.2f%6.2f]", M.T[r][0], M.T[r][1], M.T[r][2]);
}

void displayMatrix() {
    beginWorld(); drawGrid(2);
    Mat3 I = identity();
    std::vector<Rect> placed;
    {
        Rect rx = { WMAX - 0.9f, 0.3f, WMAX - 0.3f, 0.9f }, ry = { 0.3f, WMAX - 0.9f, 0.9f, WMAX - 0.3f };
        placed.push_back(rx); placed.push_back(ry);
    }
    if (mode == M_REFLECT && reflectKind == 0) {        // dotted mirror line y = x
        glColor3f(0.8f, 0.8f, 0.3f); setSize(0.16f);
        for (int i = -5; i <= 23; i += 2) setPixel(i, i);
        glColor3f(0.8f, 0.8f, 0.3f); text(FONT_S, 18.2f, 19.4f, "y = x");
        Rect rr = { 18.1f, 19.3f, 20.4f, 20.1f }; placed.push_back(rr);
    }
    // layers are drawn big -> small so every triangle stays visible on top of the next
    std::vector<TriDraw> tris;
    if (mode == M_COMPARE) {
        TriDraw st = { ST(), 1.0f, 0.35f, 1.0f, "''", 0.46f, 0.80f };
        TriDraw ts = { TS(), 0.2f, 0.85f, 1.0f, "'",  0.32f, 0.60f };
        TriDraw o = { I,    1.0f, 1.0f,  1.0f, "",   0.18f, 0.38f };
        tris.push_back(st); tris.push_back(ts); tris.push_back(o);
    }
    else {
        TriDraw res = { currentMat(), 1.0f, 0.6f, 0.2f, "'", 0.40f, 0.70f };
        TriDraw o = { I,            1.0f, 1.0f, 1.0f, "",  0.18f, 0.38f };
        tris.push_back(res); tris.push_back(o);
    }
    std::vector<std::pair<int, int> > occ;
    for (size_t i = 0; i < tris.size(); i++) { triGeom(tris[i]); triDraw(tris[i], occ); }
    for (int i = (int)tris.size() - 1; i >= 0; i--) placeLabels(tris[i], occ, placed);   // original labelled first

    // ---------------- panel
    beginPanel();
    float y = winH - 30;
    glColor3f(1.0f, 0.85f, 0.3f); text(FONT_T, 15, y, "3. Matrix Transformations"); y -= 24;
    glColor3f(0.88f, 0.9f, 0.95f);
    tline(y, 15, "Triangle A(1,1)  B(4,1)  C(2,3)");
    tline(y, 15, "s = %d    tx = %d    (ty = 0)", scaleS, transTx);
    glColor3f(0.6f, 0.65f, 0.8f); tline(y, 15, "Click a button:");
    for (int i = 0; i < 6; i++) drawButton(i);

    y = btnRect(4).y - 24;
    glColor3f(0.6f, 0.75f, 1.0f);
    switch (mode) {
    case M_TRANSLATE: tline(y, 15, "Translate by (tx,ty) = (%d,0)", transTx); tline(y, 15, "x' = x + tx     y' = y + ty"); break;
    case M_ROTATE:    tline(y, 15, "Rotate 45 deg about the origin"); tline(y, 15, "x' = x cos - y sin"); tline(y, 15, "y' = x sin + y cos"); tline(y, 15, "(dots snap to nearest grid pixel)"); break;
    case M_SCALE:     tline(y, 15, "Scale by s = %d about the origin", scaleS); tline(y, 15, "x' = s*x         y' = s*y"); break;
    case M_REFLECT:
        tline(y, 15, "Reflect about %s", reflectName[reflectKind]);
        tline(y, 15, reflectKind == 0 ? "x' = y     y' = x" : reflectKind == 1 ? "x' = x     y' = -y" : "x' = -x    y' = y");
        tline(y, 15, "(click Reflect again: next mirror)"); break;
    case M_SHEAR:     tline(y, 15, "Shear in x, shx = 0.5"); tline(y, 15, "x' = x + shx*y   y' = y"); tline(y, 15, "(dots snap to nearest grid pixel)"); break;
    default:          tline(y, 15, "T x S : scale first, then translate"); tline(y, 15, "S x T : translate first, then scale"); break;
    }
    y -= 6;

    glColor3f(1.0f, 0.85f, 0.3f);
    if (mode == M_COMPARE) {
        text(FONT_S, 15, y, "T x S"); text(FONT_S, 195, y, "S x T"); y -= 16;
        Mat3 a = TS(), b = ST();
        glColor3f(0.2f, 0.85f, 1.0f);  for (int r = 0; r < 3; r++) matRow(15, y - r * 16, a, r);
        glColor3f(1.0f, 0.4f, 1.0f);   for (int r = 0; r < 3; r++) matRow(195, y - r * 16, b, r);
        y -= 54;
    }
    else {
        tline(y, 15, "Matrix (p' = M p, homogeneous)");
        glColor3f(1.0f, 0.7f, 0.3f);
        Mat3 M = currentMat();
        for (int r = 0; r < 3; r++) { matRow(15, y, M, r); y -= 16; }
        y -= 6;
    }

    glColor3f(1.0f, 0.85f, 0.3f);
    if (mode == M_COMPARE) tline(y, 15, "Vertex  T x S        S x T");
    else                   tline(y, 15, "Vertex   old  ->  new");
    Mat3 a = TS(), b = ST(), M = currentMat();
    for (int i = 0; i < 3; i++) {
        float x1, y1, x2, y2;
        glColor3f(0.88f, 0.9f, 0.95f);
        if (mode == M_COMPARE) {
            applyM(a, TRI[i][0], TRI[i][1], x1, y1); applyM(b, TRI[i][0], TRI[i][1], x2, y2);
            tline(y, 15, "%c (%d,%d)  (%s,%s)   (%s,%s)", 'A' + i, (int)TRI[i][0], (int)TRI[i][1],
                fmtNum(x1).c_str(), fmtNum(y1).c_str(), fmtNum(x2).c_str(), fmtNum(y2).c_str());
        }
        else {
            applyM(M, TRI[i][0], TRI[i][1], x1, y1);
            tline(y, 15, "%c  (%d,%d)  ->  (%s,%s)", 'A' + i, (int)TRI[i][0], (int)TRI[i][1], fmtNum(x1).c_str(), fmtNum(y1).c_str());
        }
    }
    y -= 8;
    swatch(15, y, 1, 1, 1); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "original triangle"); y -= 16;
    if (mode == M_COMPARE) {
        swatch(15, y, 0.2f, 0.85f, 1.0f); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "T x S  (A', B', C')"); y -= 16;
        swatch(15, y, 1.0f, 0.35f, 1.0f); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "S x T  (A'', B'', C'')"); y -= 18;
        glColor3f(1.0f, 0.55f, 0.55f); tline(y, 15, "Different results: T x S != S x T");
    }
    else {
        swatch(15, y, 1.0f, 0.6f, 0.2f); glColor3f(0.9f, 0.9f, 0.9f); text(FONT_S, 36, y, "transformed triangle"); y -= 16;
    }
    panelFooter(2);
    glutSwapBuffers();
}

// ============================================================ keyboard
void keyCommon(unsigned char k, int, int) { if (k == 27 || k == 'q') exit(0); }
void keyMatrix(unsigned char k, int x, int y) {
    keyCommon(k, x, y);
    if (k >= '1' && k <= '6') selectMode(k - '1');
}

// ============================================================ console tables
void printConsole() {
    printf("\nStudent ID: %s   (d1=%d, d2=%d, d3=%d)\n", studentID.c_str(), d1, d2, d3);
    printf("Line end (%d,%d) | Circle centre (%d,%d) r=%d | s=%d tx=%d\n", lineEndX, lineEndY, cx0, cy0, radius, scaleS, transTx);
    ddaLine(0, 0, lineEndX, lineEndY, false, true);
    bresenhamLine(0, 0, lineEndX, lineEndY, false, true);
    midpointCircle(cx0, cy0, radius, false, true);
    printMat("Translate", translateM((float)transTx, 0));
    printMat("Scale", scaleM((float)scaleS, (float)scaleS));
    printMat("Rotate 45", rotateM(45));
    printMat("Reflect y=x", reflectYeqX());
    printMat("Shear", shearM(0.5f, 0));
    printMat("T x S", TS());
    printMat("S x T", ST());
    printf("\nT x S != S x T -> matrix multiplication is NOT commutative.\n");
    fflush(stdout);
}

// ============================================================ main
int main(int argc, char** argv) {
    std::cout << "Enter your Student ID (at least last 3 digits): ";
    std::cin >> studentID;
    std::string digits;
    for (char c : studentID) if (c >= '0' && c <= '9') digits += c;
    while (digits.size() < 3) digits = "0" + digits;
    size_t n = digits.size();
    d1 = digits[n - 3] - '0'; d2 = digits[n - 2] - '0'; d3 = digits[n - 1] - '0';

    lineEndX = 10 + d2;  lineEndY = 3 + (d3 % 4);
    radius = 4 + (d1 % 4);
    scaleS = 2 + (d1 % 2);
    transTx = 1 + (d2 % 3);
    printConsole();

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(WIN_W, WIN_H);

    const char* names[NWIN] = { "Lines (DDA & Bresenham)", "Midpoint Circle", "Matrix Transforms" };
    void (*disp[NWIN])() = { displayLines, displayCircle, displayMatrix };
    for (int i = 0; i < NWIN; i++) {
        glutInitWindowPosition(30 + i * 45, 30 + i * 45);
        std::string title = "ECE4701 Lab - Student ID: " + studentID + " | " + names[i];
        glutCreateWindow(title.c_str());
        winId[i] = glutGetWindow();
        glutDisplayFunc(disp[i]);
        glutKeyboardFunc(i == 2 ? keyMatrix : keyCommon);
        glutPassiveMotionFunc(onMove);
        glutEntryFunc(onEntry);
        if (i == 2) glutMouseFunc(onMouse);
    }
    glutMainLoop();
    return 0;
}