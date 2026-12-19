#include "DashboardFonts.h"

#include <ExtReaderBoard.h>

#if FREEINK_BOARD_EXT_READER

#include <EpdFontFamily.h>
#include <GfxRenderer.h>
#include <builtinFonts/notosans_8_regular.h>
#include <builtinFonts/notoserif_12_italic.h>
#include <builtinFonts/notoserif_12_regular.h>
#include <builtinFonts/notoserif_18_regular.h>
#include <builtinFonts/ubuntu_10_bold.h>
#include <builtinFonts/ubuntu_10_regular.h>

#include "SdCardFontSystem.h"

namespace dashboard {

namespace {
EpdFont serif18(&notoserif_18_regular);
EpdFont serif12(&notoserif_12_regular);
EpdFont serif12Italic(&notoserif_12_italic);
EpdFont sans10(&ubuntu_10_regular);
EpdFont sans10Bold(&ubuntu_10_bold);
EpdFont sans8(&notosans_8_regular);
}  // namespace

void installFonts(GfxRenderer& renderer) {
  renderer.insertFont(SERIF_18, EpdFontFamily(18, &serif18));
  renderer.insertFont(SERIF_12, EpdFontFamily(12, &serif12, nullptr, &serif12Italic));
  renderer.insertFont(SANS_10, EpdFontFamily(10, &sans10, &sans10Bold));
  renderer.insertFont(SANS_8, EpdFontFamily(8, &sans8));
  // Titles come from the phone in any script; Han text falls back as in the UI.
  renderer.setFallbackFont(SERIF_18, CJK_UI_12_FONT_ID);
  renderer.setFallbackFont(SERIF_12, CJK_UI_12_FONT_ID);
  renderer.setFallbackFont(SANS_10, CJK_UI_10_FONT_ID);
  renderer.setFallbackFont(SANS_8, CJK_UI_8_FONT_ID);
}

}  // namespace dashboard

#endif
