#pragma once

// Small immediate-mode LabGL UI helpers for the LabAvatar demo's physics
// panel. Rendering/slider interaction patterns are adapted from the sibling
// LabGL font demo and the sibling Sankey UI kit (orthographic top-left stage,
// rect/circle primitives, Slug glFont/glText via <labgl/labgl_font.h>),
// without pulling in any Sankey model/theme code.

#include <string>

namespace rigdemo::ui {

struct Color {
  float r = 1.0f;
  float g = 1.0f;
  float b = 1.0f;
  float a = 1.0f;
};

struct Rect {
  float x = 0.0f;
  float y = 0.0f;
  float w = 0.0f;
  float h = 0.0f;
};

struct ControlsLayout {
  Rect panel;
  Rect windRow;
  Rect hairRow;
  Rect skirtRow;
  Rect windTrack;
  Rect hairTrack;
  Rect skirtTrack;
};

bool initFonts(const std::string& fontPath);
void shutdownFonts();
bool fontsReady();

float logicalScale(int fbH);
float logicalWidth(int fbW, int fbH);
float logicalHeight();
ControlsLayout controlsLayout(int fbW, int fbH);
bool contains(const Rect& rect, float x, float y);

void beginFrame(int fbW, int fbH);
void endFrame();

void fillRect(const Rect& rect, Color color);
void strokeRect(const Rect& rect, float thickness, Color color);
void fillCircle(float cx, float cy, float radius, Color color, int segments = 24);
void drawLine(float x0, float y0, float x1, float y1, Color color, float width = 1.0f);
void drawText(float x, float baselineY, float pt, Color color, const std::string& text);
float textWidth(float pt, const std::string& text);

void drawSliderRow(const Rect& row,
                   const Rect& track,
                   const char* label,
                   double value,
                   double minValue,
                   double maxValue,
                   bool active,
                   bool hovered);
void drawControlsPanel(int fbW,
                       int fbH,
                       double windStrength,
                       double hairStiffness,
                       double skirtStiffness,
                       const std::string& sourceLine,
                       const std::string& statusLine,
                       int activeSlider,
                       int hoveredSlider);

}  // namespace rigdemo::ui
