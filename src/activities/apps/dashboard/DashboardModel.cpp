#include "DashboardModel.h"

#include <ArduinoJson.h>

#include <algorithm>
#include <cstring>

namespace dashboard {

namespace {

struct BlockKind {
  const char* name;
  BlockType type;
  uint8_t sizes[3];
};

constexpr BlockKind BLOCK_KINDS[] = {
    {"date", BlockType::Date, {1, 2, 0}},           {"calendar", BlockType::Calendar, {2, 3, 4}},
    {"reminders", BlockType::Reminders, {2, 3, 0}}, {"news", BlockType::News, {2, 3, 0}},
    {"quote", BlockType::Quote, {1, 2, 4}},
};

bool hasSize(const Block& block) {
  for (const BlockKind& kind : BLOCK_KINDS) {
    if (kind.type != block.type) continue;
    return block.rows != 0 && std::find(std::begin(kind.sizes), std::end(kind.sizes), block.rows) != std::end(kind.sizes);
  }
  return false;
}

bool isPictograph(const uint32_t cp) {
  return cp >= 0x1F000 || (cp >= 0x2600 && cp <= 0x27BF) || (cp >= 0x2B00 && cp <= 0x2BFF) ||
         (cp >= 0xFE00 && cp <= 0xFE0F) || cp == 0x200D || cp == 0x20E3;
}

std::string text(JsonVariantConst value) {
  const char* raw = value.as<const char*>();
  return raw ? withoutPictographs(raw) : std::string();
}

std::vector<Block> parseLayout(JsonArrayConst array) {
  std::vector<Block> layout;
  for (JsonObjectConst item : array) {
    const char* name = item["type"] | "";
    // A block this firmware doesn't know is left out, so a newer app still works.
    for (const BlockKind& kind : BLOCK_KINDS) {
      if (strcmp(name, kind.name) == 0) layout.push_back({kind.type, item["rows"] | uint8_t{0}});
    }
  }
  return layout;
}

}  // namespace

const std::vector<Block>& defaultLayout() {
  static const std::vector<Block> layout = {{BlockType::Date, 1},
                                            {BlockType::Calendar, 2},
                                            {BlockType::Reminders, 2},
                                            {BlockType::News, 2},
                                            {BlockType::Quote, 1}};
  return layout;
}

bool validLayout(const std::vector<Block>& layout) {
  if (layout.empty()) return false;
  int rows = 0;
  uint32_t seen = 0;
  for (const Block& block : layout) {
    const uint32_t bit = 1u << static_cast<uint8_t>(block.type);
    if ((seen & bit) || !hasSize(block)) return false;
    seen |= bit;
    rows += block.rows;
  }
  return rows <= SCREEN_ROWS;
}

std::string withoutPictographs(const std::string& input) {
  std::string out;
  out.reserve(input.size());
  for (size_t i = 0; i < input.size();) {
    const uint8_t lead = static_cast<uint8_t>(input[i]);
    const size_t length = lead < 0x80 ? 1 : lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : lead >= 0xC0 ? 2 : 0;
    if (length == 0 || i + length > input.size()) {  // stray or cut-off byte
      ++i;
      continue;
    }
    uint32_t cp = length == 1 ? lead : lead & (0x7F >> length);
    for (size_t k = 1; k < length; ++k) cp = (cp << 6) | (static_cast<uint8_t>(input[i + k]) & 0x3F);
    if (cp < 0x20) cp = ' ';
    if (cp == ' ') {
      if (!out.empty() && out.back() != ' ') out.push_back(' ');
    } else if (!isPictograph(cp)) {
      out.append(input, i, length);
    }
    i += length;
  }
  while (!out.empty() && out.back() == ' ') out.pop_back();
  return out;
}

bool parseSnapshot(const char* json, const size_t length, Snapshot& out) {
  JsonDocument doc;
  if (deserializeJson(doc, json, length)) return false;
  if ((doc["v"] | 0) != SNAPSHOT_VERSION) return false;

  Snapshot next;
  next.loaded = true;
  next.synced = doc["synced"] | int64_t{0};
  next.eventsUntil = doc["calendar"]["until"] | int64_t{0};
  next.showTomorrow = doc["calendar"]["showTomorrow"] | true;
  next.newsFetched = doc["news"]["fetched"] | int64_t{0};
  next.layout = parseLayout(doc["layout"]);
  if (!validLayout(next.layout)) next.layout = defaultLayout();

  for (JsonObjectConst item : doc["calendar"]["events"].as<JsonArrayConst>()) {
    Event event;
    event.title = text(item["title"]);
    event.place = text(item["place"]);
    event.start = item["start"] | int64_t{0};
    event.end = item["end"] | int64_t{0};
    event.allDay = item["allDay"] | false;
    if (event.start <= 0) continue;
    event.end = std::max(event.end, event.start);
    next.events.push_back(std::move(event));
  }
  std::stable_sort(next.events.begin(), next.events.end(),
                   [](const Event& a, const Event& b) { return a.start < b.start; });

  for (JsonObjectConst item : doc["reminders"].as<JsonArrayConst>()) {
    Reminder reminder;
    reminder.title = text(item["title"]);
    reminder.due = item["due"] | int64_t{0};
    reminder.timed = item["timed"] | false;
    if (!reminder.title.empty()) next.reminders.push_back(std::move(reminder));
  }
  std::stable_sort(next.reminders.begin(), next.reminders.end(), [](const Reminder& a, const Reminder& b) {
    if ((a.due == 0) != (b.due == 0)) return b.due == 0;
    return a.due < b.due;
  });

  for (JsonObjectConst item : doc["news"]["items"].as<JsonArrayConst>()) {
    Headline headline{text(item["title"]), text(item["source"])};
    if (!headline.title.empty()) next.news.push_back(std::move(headline));
  }
  for (JsonObjectConst item : doc["quotes"].as<JsonArrayConst>()) {
    Quote quote{text(item["text"]), text(item["by"])};
    if (!quote.text.empty()) next.quotes.push_back(std::move(quote));
  }
  if (doc.overflowed()) return false;
  out = std::move(next);
  return true;
}

time_t dayStart(const time_t at, const int days) {
  std::tm local{};
  localtime_r(&at, &local);
  local.tm_hour = local.tm_min = local.tm_sec = 0;
  local.tm_mday += days;
  local.tm_isdst = -1;
  return mktime(&local);
}

Agenda agendaAt(const Snapshot& snapshot, const time_t now) {
  Agenda agenda;
  const time_t tomorrow = dayStart(now, 1);
  const time_t dayAfter = dayStart(now, 2);
  for (const Event& event : snapshot.events) {
    // An event with no length still counts until its minute is over.
    if (std::max(event.end, event.start + 60) > now && event.start < tomorrow) agenda.events.push_back(&event);
  }
  if (agenda.events.empty() && snapshot.showTomorrow) {
    for (const Event& event : snapshot.events) {
      if (event.start >= tomorrow && event.start < dayAfter) agenda.events.push_back(&event);
    }
    agenda.tomorrow = !agenda.events.empty();
  }
  if (!agenda.events.empty()) {
    agenda.state = Agenda::State::Events;
  } else if (!snapshot.loaded || snapshot.eventsUntil < tomorrow) {
    // An empty list past what the phone sent is missing data, not a free day.
    agenda.state = Agenda::State::OutOfDate;
  }
  return agenda;
}

const Quote* quoteAt(const Snapshot& snapshot, const time_t now) {
  if (snapshot.quotes.empty()) return nullptr;
  std::tm local{};
  localtime_r(&now, &local);
  const size_t day = static_cast<size_t>(local.tm_year) * 366 + static_cast<size_t>(local.tm_yday);
  return &snapshot.quotes[day % snapshot.quotes.size()];
}

}  // namespace dashboard
