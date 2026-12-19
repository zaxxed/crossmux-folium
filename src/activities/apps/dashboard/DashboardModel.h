#pragma once

#include <cstddef>
#include <cstdint>
#include <ctime>
#include <string>
#include <vector>

// The dashboard's data: what the phone last sent, and what of it to show now.
// No display, storage or Arduino dependencies, so it is tested on the host
// (folium/firmware/reader/tools/dashboard_host).
namespace dashboard {

constexpr int SCREEN_ROWS = 8;
constexpr int SNAPSHOT_VERSION = 1;

enum class BlockType : uint8_t { Date, Calendar, Reminders, News, Quote };

struct Block {
  BlockType type;
  uint8_t rows;
};

struct Event {
  std::string title;
  std::string place;
  time_t start = 0;
  time_t end = 0;
  bool allDay = false;
};

struct Reminder {
  std::string title;
  time_t due = 0;      // 0: no date
  bool timed = false;  // due at a time, not just on a day
};

struct Headline {
  std::string title;
  std::string source;
};

struct Quote {
  std::string text;
  std::string by;
};

struct Snapshot {
  bool loaded = false;
  time_t synced = 0;
  time_t eventsUntil = 0;  // the phone sent events up to here
  time_t newsFetched = 0;
  bool showTomorrow = true;
  std::vector<Block> layout;
  std::vector<Event> events;        // by start
  std::vector<Reminder> reminders;  // by due date, undated last
  std::vector<Headline> news;
  std::vector<Quote> quotes;
};

struct Agenda {
  enum class State : uint8_t { Events, Nothing, OutOfDate };
  State state = State::Nothing;
  bool tomorrow = false;
  std::vector<const Event*> events;
};

const std::vector<Block>& defaultLayout();
// Each block once, in a size it has, and no taller than the screen.
bool validLayout(const std::vector<Block>& layout);

// Leaves `out` unchanged and returns false for anything but a version 1 snapshot.
// An invalid layout in a good snapshot becomes the default one.
bool parseSnapshot(const char* json, size_t length, Snapshot& out);

// Local midnight `days` after the day holding `at`.
time_t dayStart(time_t at, int days = 0);

// What is left of today; after the last event, tomorrow if the phone asks for it.
Agenda agendaAt(const Snapshot& snapshot, time_t now);

// One quote a day, in turn. nullptr without quotes.
const Quote* quoteAt(const Snapshot& snapshot, time_t now);

// Drops emoji and other pictographs, which the fonts have no glyphs for.
std::string withoutPictographs(const std::string& text);

}  // namespace dashboard
