#define GL_SILENCE_DEPRECATION
#define RGFWDEF

#if defined(LABGL_BACKEND_METAL) || defined(LABGL_BACKEND_VULKAN)
#  define RGFW_NO_GL_HEADER
#else
#  define RGFW_OPENGL
#  define RGFW_NO_GL_HEADER
#endif

#include "ui_kit.h"

#include "showcase_host.h"

#include <labgl/labgl_dispatch.h>
#include <labgl/labgl_font.h>
#include <labgl/labgl_redefine.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>

namespace rigdemo::ui {

namespace {

std::string gFontPath;
bool gFontsReady = false;
float gViewW = 1280.0f;
float gViewH = 800.0f;

constexpr Color kPanelBg{0.055f, 0.065f, 0.095f, 0.86f};
constexpr Color kPanelBorder{0.28f, 0.34f, 0.46f, 0.95f};
constexpr Color kText{0.92f, 0.95f, 1.00f, 1.0f};
constexpr Color kTextSoft{0.62f, 0.70f, 0.82f, 1.0f};
constexpr Color kAccent{0.20f, 0.85f, 1.00f, 1.0f};
constexpr Color kAccentActive{1.00f, 0.75f, 0.10f, 1.0f};
constexpr Color kTrack{0.14f, 0.17f, 0.24f, 1.0f};
constexpr Color kRowHover{0.20f, 0.24f, 0.34f, 0.55f};

Rect rowFor(const Rect& panel, int index) {
  return Rect{panel.x + 10.0f, panel.y + 54.0f + static_cast<float>(index) * 42.0f,
              panel.w - 20.0f, 40.0f};
}

Rect trackFor(const Rect& row) {
  return Rect{row.x + 8.0f, row.y + 25.0f, row.w - 16.0f, 7.0f};
}

}  // namespace

bool initFonts(const std::string& fontPath) {
  glFontInit();
  gFontPath = fontPath;
  gFontsReady = false;
  if (!gFontPath.empty() && std::filesystem::exists(gFontPath)) {
    glFont(gFontPath.c_str(), 12.0f);
    gFontsReady = true;
  } else {
    gFontPath.clear();
  }
  return gFontsReady;
}

void shutdownFonts() {
  if (gFontsReady) {
    glFontShutdown();
    gFontsReady = false;
  }
}

bool fontsReady() { return gFontsReady; }

float logicalScale(int fbH) { return fbH > 0 ? static_cast<float>(fbH) / 800.0f : 1.0f; }
float logicalWidth(int fbW, int fbH) {
  const float scale = logicalScale(fbH);
  return scale > 0.0f ? static_cast<float>(fbW) / scale : 1280.0f;
}
float logicalHeight() { return 800.0f; }

ControlsLayout controlsLayout(int fbW, int fbH) {
  (void)logicalWidth(fbW, fbH);
  ControlsLayout layout;
  layout.panel = Rect{16.0f, 16.0f, 360.0f, 246.0f};
  layout.windRow = rowFor(layout.panel, 0);
  layout.hairRow = rowFor(layout.panel, 1);
  layout.skirtRow = rowFor(layout.panel, 2);
  layout.windTrack = trackFor(layout.windRow);
  layout.hairTrack = trackFor(layout.hairRow);
  layout.skirtTrack = trackFor(layout.skirtRow);
  return layout;
}

bool contains(const Rect& rect, float x, float y) {
  return x >= rect.x && y >= rect.y && x <= rect.x + rect.w && y <= rect.y + rect.h;
}

void beginFrame(int fbW, int fbH) {
  gViewH = 800.0f;
  gViewW = logicalWidth(fbW, fbH);
  glViewport(0, 0, fbW, fbH);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  glOrtho(0.0, static_cast<double>(gViewW), static_cast<double>(gViewH), 0.0, -1.0, 1.0);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_TEXTURE_2D);
  glDisable(GL_CULL_FACE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void endFrame() {
  glDisable(GL_BLEND);
  glEnable(GL_DEPTH_TEST);
  glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
}

void fillRect(const Rect& rect, Color color) {
  glDisable(GL_TEXTURE_2D);
  glColor4f(color.r, color.g, color.b, color.a);
  glBegin(GL_QUADS);
  glVertex2f(rect.x, rect.y);
  glVertex2f(rect.x + rect.w, rect.y);
  glVertex2f(rect.x + rect.w, rect.y + rect.h);
  glVertex2f(rect.x, rect.y + rect.h);
  glEnd();
}

void strokeRect(const Rect& rect, float thickness, Color color) {
  if (rect.w <= 0.0f || rect.h <= 0.0f) return;
  fillRect(Rect{rect.x, rect.y, rect.w, thickness}, color);
  fillRect(Rect{rect.x, rect.y + rect.h - thickness, rect.w, thickness}, color);
  fillRect(Rect{rect.x, rect.y, thickness, rect.h}, color);
  fillRect(Rect{rect.x + rect.w - thickness, rect.y, thickness, rect.h}, color);
}

void fillCircle(float cx, float cy, float radius, Color color, int segments) {
  if (radius <= 0.0f) return;
  glDisable(GL_TEXTURE_2D);
  glColor4f(color.r, color.g, color.b, color.a);
  glBegin(GL_TRIANGLE_FAN);
  glVertex2f(cx, cy);
  for (int i = 0; i <= segments; ++i) {
    const float angle = 6.28318530718f * static_cast<float>(i) / static_cast<float>(segments);
    glVertex2f(cx + std::cos(angle) * radius, cy + std::sin(angle) * radius);
  }
  glEnd();
}

void drawLine(float x0, float y0, float x1, float y1, Color color, float width) {
  if (width <= 1.001f) {
    glDisable(GL_TEXTURE_2D);
    glColor4f(color.r, color.g, color.b, color.a);
    glBegin(GL_LINES);
    glVertex2f(x0, y0);
    glVertex2f(x1, y1);
    glEnd();
    return;
  }
  const float dx = x1 - x0;
  const float dy = y1 - y0;
  const float len = std::sqrt(dx * dx + dy * dy);
  if (len < 1e-5f) return;
  const float nx = -dy / len * width * 0.5f;
  const float ny = dx / len * width * 0.5f;
  glDisable(GL_TEXTURE_2D);
  glColor4f(color.r, color.g, color.b, color.a);
  glBegin(GL_QUADS);
  glVertex2f(x0 + nx, y0 + ny);
  glVertex2f(x1 + nx, y1 + ny);
  glVertex2f(x1 - nx, y1 - ny);
  glVertex2f(x0 - nx, y0 - ny);
  glEnd();
}

float textWidth(float pt, const std::string& text) {
  if (text.empty()) return 0.0f;
  if (gFontsReady) {
    const float width = glTextMeasure(gFontPath.c_str(), pt, text.c_str());
    if (width > 0.0f) return width;
  }
  return static_cast<float>(text.size()) * pt * 0.62f;
}

void drawText(float x, float baselineY, float pt, Color color, const std::string& text) {
  if (text.empty() || !gFontsReady) return;
  glFont(gFontPath.c_str(), pt);
  glBegin(GL_FONT);
  glColor4f(color.r, color.g, color.b, color.a);
  glText(x, baselineY, 0.0f, text.c_str());
  glEnd();
}

void drawSliderRow(const Rect& row,
                   const Rect& track,
                   const char* label,
                   double value,
                   double minValue,
                   double maxValue,
                   bool active,
                   bool hovered) {
  if (active || hovered) fillRect(row, kRowHover);
  char valueText[32];
  std::snprintf(valueText, sizeof(valueText), "%.2f", value);
  const Color labelColor = active ? kAccentActive : kText;
  drawText(row.x + 6.0f, row.y + 16.0f, 11.0f, labelColor, label);
  drawText(row.x + row.w - 6.0f - textWidth(11.0f, valueText), row.y + 16.0f, 11.0f,
           kTextSoft, valueText);
  fillRect(track, kTrack);
  const double range = maxValue > minValue ? maxValue - minValue : 1.0;
  const float t = static_cast<float>(std::clamp((value - minValue) / range, 0.0, 1.0));
  const float fillW = track.w * t;
  if (fillW > 0.0f) {
    fillRect(Rect{track.x, track.y, fillW, track.h}, active ? kAccentActive : kAccent);
  }
  const float knobX = track.x + fillW;
  const float knobY = track.y + track.h * 0.5f;
  const float radius = active ? 6.5f : 5.5f;
  fillCircle(knobX, knobY, radius + 1.0f, Color{0.02f, 0.03f, 0.05f, 0.9f});
  fillCircle(knobX, knobY, radius, active ? kAccentActive : kText);
}

void drawControlsPanel(int fbW,
                       int fbH,
                       double windStrength,
                       double hairStiffness,
                       double skirtStiffness,
                       const std::string& sourceLine,
                       const std::string& statusLine,
                       int activeSlider,
                       int hoveredSlider) {
  const ControlsLayout layout = controlsLayout(fbW, fbH);
  const Rect& panel = layout.panel;
  fillRect(panel, kPanelBg);
  strokeRect(panel, 1.0f, kPanelBorder);
  drawText(panel.x + 12.0f, panel.y + 23.0f, 13.0f, kText, "LabAvatar physics");
  drawText(panel.x + 12.0f, panel.y + 41.0f, 9.5f, kTextSoft, sourceLine);
  drawSliderRow(layout.windRow, layout.windTrack, "Wind strength", windStrength, 0.0, 1.0,
                activeSlider == 0, hoveredSlider == 0);
  drawSliderRow(layout.hairRow, layout.hairTrack, "Hair stiffness", hairStiffness, 0.0, 1.0,
                activeSlider == 1, hoveredSlider == 1);
  drawSliderRow(layout.skirtRow, layout.skirtTrack, "Skirt stiffness", skirtStiffness, 0.0, 1.0,
                activeSlider == 2, hoveredSlider == 2);
  drawText(panel.x + 12.0f, panel.y + 220.0f, 9.0f, kTextSoft,
           "Drag the red target cross to move the reach constraint");
  drawText(panel.x + 12.0f, panel.y + 236.0f, 9.0f, kTextSoft, statusLine);
}

}  // namespace rigdemo::ui
