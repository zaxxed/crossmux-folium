#pragma once

class GfxRenderer;

namespace dashboard {

// The dashboard's own fonts: the UI ones change size with the theme, and the
// built-in reader IDs all share one sans fallback.
constexpr int SERIF_18 = 0x464F4C01;
constexpr int SERIF_12 = 0x464F4C02;  // has italic
constexpr int SANS_10 = 0x464F4C03;   // has bold
constexpr int SANS_8 = 0x464F4C04;

void installFonts(GfxRenderer& renderer);

}  // namespace dashboard
