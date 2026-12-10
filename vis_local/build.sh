#!/usr/bin/env bash
# Build the ASVLite local visualizer
set -e
cd "$(dirname "$0")"

IMGUI=$HOME/third_party/imgui
IMPLOT=$HOME/third_party/implot
ASV=$HOME/ASVLite/cpp_current
OUT=${1:-/tmp/asvlite_local}

g++ -std=c++20 -O2 \
  main.cpp \
  $IMGUI/imgui.cpp $IMGUI/imgui_draw.cpp \
  $IMGUI/imgui_widgets.cpp $IMGUI/imgui_tables.cpp \
  $IMGUI/backends/imgui_impl_glfw.cpp \
  $IMGUI/backends/imgui_impl_opengl3.cpp \
  $IMPLOT/implot.cpp $IMPLOT/implot_items.cpp \
  -I. \
  -I$ASV/include -I/usr/include/eigen3 \
  -I$IMGUI -I$IMGUI/backends -I$IMPLOT \
  -lglfw -lGLEW -lGL \
  -o "$OUT"

echo "Built: $OUT"
echo "Run:   DISPLAY=:0 $OUT"
