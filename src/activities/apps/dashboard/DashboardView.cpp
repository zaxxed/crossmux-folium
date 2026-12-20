#include "DashboardView.h"

#include <GfxRenderer.h>
#include <I18n.h>

#include <algorithm>
#include <cstdio>
#include <string>

#include "DashboardFonts.h"

namespace dashboard {

namespace {

constexpr int MARGIN = 26;
constexpr int ROW_HEIGHT = 94;
constexpr int TOP = 8;  // keeps a first block's rule off the edge of the glass
constexpr int FOOTER_HEIGHT = 40;
constexpr int HEADER_HEIGHT = 34;
constexpr int HEADER_BASELINE = 26;
constexpr int GAP = 12;

constexpr const char* WEEKDAYS[] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};
constexpr const char* MONTHS[] = {"January", "February", "March",     "April",   "May",      "June",
                                  "July",    "August",   "September", "October", "November", "December"};

std::tm localTime(const time_t at) {
  std::tm local{};
  localtime_r(&at, &local);
  return local;
}

std::string timeText(const time_t at, const bool use12Hour) {
  const std::tm local = localTime(at);
  char buffer[16];
  if (use12Hour) {
    const int hour = local.tm_hour % 12 == 0 ? 12 : local.tm_hour % 12;
    snprintf(buffer, sizeof(buffer), "%d:%02d %s", hour, local.tm_min, local.tm_hour < 12 ? "am" : "pm");
  } else {
    snprintf(buffer, sizeof(buffer), "%02d:%02d", local.tm_hour, local.tm_min);
  }
  return buffer;
}

std::string shortDate(const time_t at) {
  const std::tm local = localTime(at);
  char buffer[16];
  snprintf(buffer, sizeof(buffer), "%d %.3s", local.tm_mday, MONTHS[local.tm_mon]);
  return buffer;
}

std::string shortWeekday(const time_t at) { return std::string(WEEKDAYS[localTime(at).tm_wday], 3); }

// A moment in the past: the time today, with the weekday this week, else the date.
std::string pastText(const time_t at, const Context& context) {
  if (at >= dayStart(context.now)) return timeText(at, context.use12Hour);
  if (at >= dayStart(context.now, -6)) return shortWeekday(at) + " " + timeText(at, context.use12Hour);
  return shortDate(at);
}

std::string dueText(const Reminder& reminder, const Context& context) {
  if (reminder.due == 0) return {};
  if (reminder.due < dayStart(context.now) || (reminder.timed && reminder.due < context.now)) {
    return tr(STR_DASHBOARD_OVERDUE);
  }
  if (reminder.due < dayStart(context.now, 1)) {
    return reminder.timed ? timeText(reminder.due, context.use12Hour) : std::string(tr(STR_DASHBOARD_TODAY));
  }
  if (reminder.due < dayStart(context.now, 7)) return shortWeekday(reminder.due);
  return shortDate(reminder.due);
}

struct Area {
  int y;
  int height;
};

class Painter {
 public:
  Painter(const GfxRenderer& renderer, const Snapshot& snapshot, const Context& context)
      : r_(renderer), data_(snapshot), context_(context), width_(renderer.getScreenWidth() - 2 * MARGIN) {}

  void block(const Block& block, const Area area) const {
    switch (block.type) {
      case BlockType::Date:
        return date(area, block.rows);
      case BlockType::Calendar:
        return calendar(area, block.rows);
      case BlockType::Reminders:
        return reminders(area, block.rows);
      case BlockType::News:
        return news(area, block.rows);
      case BlockType::Quote:
        return quote(area, block.rows);
    }
  }

  // Before the first sync there is nothing to lay out: the date, and what to do next.
  void welcome() const {
    date({TOP, 2 * ROW_HEIGHT}, 2);
    const Area rest{TOP + 2 * ROW_HEIGHT, 6 * ROW_HEIGHT};
    rule(rest.y);
    paragraph(rest, SERIF_18, EpdFontFamily::REGULAR,
              r_.wrappedText(SERIF_18, tr(STR_DASHBOARD_OPEN_APP), width_, 3), {});
  }

  void footer() const {
    const Area area{r_.getScreenHeight() - FOOTER_HEIGHT, FOOTER_HEIGHT};
    if (context_.now != 0) {
      left(SANS_8, area, (std::string(tr(STR_DASHBOARD_AS_OF)) + " " + shortWeekday(context_.now) + " " +
                          timeText(context_.now, context_.use12Hour)));
    }
    std::string synced;
    if (!data_.loaded) {
      synced = tr(STR_DASHBOARD_NOT_SYNCED);
    } else if (data_.synced != 0 && context_.now != 0) {
      synced = std::string(tr(STR_DASHBOARD_SYNCED)) + " " + pastText(data_.synced, context_);
    }
    r_.drawText(SANS_8, MARGIN + (width_ - r_.getTextWidth(SANS_8, synced.c_str())) / 2, centred(SANS_8, area),
                synced.c_str());
    char battery[32];
    snprintf(battery, sizeof(battery), "%s %d%%", tr(STR_DASHBOARD_BATTERY), context_.batteryPercent);
    right(SANS_8, area, battery);
  }

 private:
  const GfxRenderer& r_;
  const Snapshot& data_;
  const Context& context_;
  const int width_;

  int centred(const int font, const Area area) const { return area.y + (area.height - r_.getLineHeight(font)) / 2; }

  void left(const int font, const Area area, const std::string& text,
            const EpdFontFamily::Style style = EpdFontFamily::REGULAR) const {
    r_.drawText(font, MARGIN, centred(font, area), text.c_str(), true, style);
  }

  // Returns the width used.
  int right(const int font, const Area area, const std::string& text) const {
    if (text.empty()) return 0;
    const int textWidth = r_.getTextWidth(font, text.c_str());
    r_.drawText(font, MARGIN + width_ - textWidth, centred(font, area), text.c_str());
    return textWidth;
  }

  void rule(const int y) const { r_.fillRect(MARGIN, y, width_, 2); }

  // Between rows: every third pixel, which reads as a light grey line.
  void hairline(const int y) const {
    for (int x = MARGIN; x < MARGIN + width_; x += 3) r_.fillRect(x, y, 1, 1);
  }

  // Rule and heading. Returns the space below them.
  Area heading(const Area area, const char* title, const std::string& note) const {
    rule(area.y);
    const int baseline = area.y + HEADER_BASELINE;  // shared, though the two sizes differ
    r_.drawText(SANS_10, MARGIN, baseline - r_.getFontAscenderSize(SANS_10), title, true, EpdFontFamily::BOLD);
    r_.drawText(SANS_8, MARGIN + width_ - r_.getTextWidth(SANS_8, note.c_str()),
                baseline - r_.getFontAscenderSize(SANS_8), note.c_str());
    return {area.y + HEADER_HEIGHT, area.height - HEADER_HEIGHT};
  }

  void message(const Area area, const char* text) const {
    hairline(area.y);
    left(SERIF_12, {area.y, std::min(area.height, 64)}, r_.truncatedText(SERIF_12, text, width_));
  }

  void date(const Area area, const int rows) const {
    if (context_.now == 0) return left(SERIF_18, area, tr(STR_DASHBOARD_CLOCK_NOT_SET));
    const std::tm local = localTime(context_.now);
    const std::string day = std::to_string(local.tm_mday);
    if (rows == 1) {
      const std::string weekday = std::string(WEEKDAYS[local.tm_wday]) + " " + day + " ";
      std::string text = weekday + MONTHS[local.tm_mon];
      if (r_.getTextWidth(SERIF_18, text.c_str()) > width_) text = weekday + std::string(MONTHS[local.tm_mon], 3);
      return left(SERIF_18, area, text);
    }
    constexpr int SCALE = 256 * 7 / 2;
    int32_t unused = 0;
    int digitTop = 0;
    r_.getCodepointMetrics(SERIF_18, '0', EpdFontFamily::REGULAR, unused, digitTop);
    const int baseline = area.y + (area.height + digitTop * SCALE / 256) / 2;
    int x = MARGIN - 4;
    for (const char digit : day) x += r_.drawScaledCodepoint(SERIF_18, digit, EpdFontFamily::REGULAR, x, baseline, SCALE);
    x += 22;
    const std::string month = std::string(MONTHS[local.tm_mon]) + " " + std::to_string(local.tm_year + 1900);
    const int weekdayHeight = r_.getLineHeight(SERIF_18);
    const int top = area.y + (area.height - weekdayHeight - r_.getLineHeight(SANS_10)) / 2;
    r_.drawText(SERIF_18, x, top, WEEKDAYS[local.tm_wday]);
    r_.drawText(SANS_10, x, top + weekdayHeight, month.c_str());
  }

  void calendar(const Area area, const int rows) const {
    const char* title = tr(STR_DASHBOARD_CALENDAR);
    if (context_.now == 0) return message(heading(area, title, {}), tr(STR_DASHBOARD_CLOCK_NOT_SET));
    const Agenda agenda = agendaAt(data_, context_.now);
    if (agenda.state != Agenda::State::Events) {
      const bool old = agenda.state == Agenda::State::OutOfDate;
      return message(heading(area, title, tr(STR_DASHBOARD_TODAY)),
                     old ? tr(STR_DASHBOARD_OPEN_APP) : tr(STR_DASHBOARD_NOTHING_SCHEDULED));
    }
    const int slots = rows == 2 ? 2 : rows == 3 ? 4 : 5;
    const int shown = std::min<int>(slots, agenda.events.size());
    std::string note = agenda.tomorrow ? tr(STR_DASHBOARD_TOMORROW) : tr(STR_DASHBOARD_TODAY);
    const int more = static_cast<int>(agenda.events.size()) - shown;
    if (more > 0) note += ", " + std::to_string(more) + " " + tr(STR_DASHBOARD_MORE);
    const Area body = heading(area, title, note);

    const int timeWidth = context_.use12Hour ? 108 : 78;
    const int height = rows == 2 ? 72 : rows == 3 ? 62 : 68;
    const time_t today = dayStart(context_.now);
    for (int i = 0; i < shown; ++i) {
      const Event& event = *agenda.events[i];
      const Area row{body.y + i * height, height};
      hairline(row.y);
      const std::string time = event.allDay           ? tr(STR_DASHBOARD_ALL_DAY)
                               : event.start < today ? tr(STR_DASHBOARD_NOW)
                                                     : timeText(event.start, context_.use12Hour);
      left(SANS_10, row, time, EpdFontFamily::BOLD);
      twoLines(row, MARGIN + timeWidth, width_ - timeWidth, event.title, event.place);
    }
  }

  void twoLines(const Area row, const int x, const int width, const std::string& title, const std::string& note) const {
    const int titleHeight = r_.getLineHeight(SERIF_12);
    const int noteHeight = note.empty() ? 0 : r_.getLineHeight(SANS_8);
    const int top = row.y + (row.height - titleHeight - noteHeight) / 2;
    r_.drawText(SERIF_12, x, top, r_.truncatedText(SERIF_12, title.c_str(), width).c_str());
    if (!note.empty()) {
      r_.drawText(SANS_8, x, top + titleHeight, r_.truncatedText(SANS_8, note.c_str(), width).c_str());
    }
  }

  void reminders(const Area area, const int rows) const {
    const char* title = tr(STR_DASHBOARD_REMINDERS);
    if (data_.reminders.empty()) return message(heading(area, title, {}), tr(STR_DASHBOARD_NO_REMINDERS));
    const Area body =
        heading(area, title, std::to_string(data_.reminders.size()) + " " + tr(STR_DASHBOARD_OPEN_COUNT));
    const int shown = std::min<int>(rows == 2 ? 3 : 5, data_.reminders.size());
    const int height = rows == 2 ? 50 : 49;
    constexpr int CIRCLE = 18;
    for (int i = 0; i < shown; ++i) {
      const Reminder& reminder = data_.reminders[i];
      const Area row{body.y + i * height, height};
      hairline(row.y);
      r_.drawRoundedRect(MARGIN, row.y + (height - CIRCLE) / 2, CIRCLE, CIRCLE, 2, CIRCLE / 2, true);
      const int due = context_.now == 0 ? 0 : right(SANS_8, row, dueText(reminder, context_));
      const int x = MARGIN + CIRCLE + 14;
      const std::string text =
          r_.truncatedText(SERIF_12, reminder.title.c_str(), MARGIN + width_ - x - (due ? due + GAP : 0));
      r_.drawText(SERIF_12, x, centred(SERIF_12, row), text.c_str());
    }
  }

  void news(const Area area, const int rows) const {
    const char* title = tr(STR_DASHBOARD_NEWS);
    if (data_.news.empty()) {
      return message(heading(area, title, {}), tr(STR_DASHBOARD_NO_NEWS));
    }
    const bool dated = data_.newsFetched != 0 && context_.now != 0;
    const Area body = heading(area, title, dated ? pastText(data_.newsFetched, context_) : std::string());
    // Each story has room for a two-line headline and its source.
    const int slots = rows == 2 ? 2 : 3;
    const int height = body.height / slots;
    const int shown = std::min<int>(slots, data_.news.size());
    const int lineHeight = r_.getLineHeight(SANS_10);
    for (int i = 0; i < shown; ++i) {
      const Headline& headline = data_.news[i];
      const Area row{body.y + i * height, height};
      hairline(row.y);
      const auto lines = r_.wrappedText(SANS_10, headline.title.c_str(), width_, 2);
      const int sourceHeight = headline.source.empty() ? 0 : r_.getLineHeight(SANS_8);
      int y = row.y + (row.height - static_cast<int>(lines.size()) * lineHeight - sourceHeight) / 2;
      for (const std::string& line : lines) {
        r_.drawText(SANS_10, MARGIN, y, line.c_str());
        y += lineHeight;
      }
      if (sourceHeight) r_.drawText(SANS_8, MARGIN, y, r_.truncatedText(SANS_8, headline.source.c_str(), width_).c_str());
    }
  }

  void quote(const Area area, const int rows) const {
    rule(area.y);
    const Area body{area.y + 2, area.height - 2};
    const Quote* quote = quoteAt(data_, context_.now);
    if (!quote) return left(SERIF_12, body, tr(STR_DASHBOARD_NO_QUOTES));

    if (rows == 1) {
      constexpr auto STYLE = EpdFontFamily::ITALIC;
      const int by = r_.getTextWidth(SANS_8, quote->by.c_str());
      if (r_.getTextWidth(SERIF_12, quote->text.c_str(), STYLE) + GAP + by <= width_) {
        left(SERIF_12, body, quote->text, STYLE);
        right(SANS_8, body, quote->by);
        return;
      }
      return paragraph(body, SERIF_12, STYLE, r_.wrappedText(SERIF_12, quote->text.c_str(), width_, 2, STYLE), {});
    }
    // The larger size if the whole quote fits in it.
    const int byHeight = quote->by.empty() ? 0 : r_.getLineHeight(SANS_10) + GAP;
    for (const int font : {SERIF_18, SERIF_12}) {
      const int lines = (body.height - byHeight - GAP) / r_.getLineHeight(font);
      const auto wrapped = r_.wrappedText(font, quote->text.c_str(), width_, lines + 1);
      if (static_cast<int>(wrapped.size()) <= lines) {
        return paragraph(body, font, EpdFontFamily::REGULAR, wrapped, quote->by);
      }
      if (font == SERIF_12) {
        paragraph(body, font, EpdFontFamily::REGULAR, r_.wrappedText(font, quote->text.c_str(), width_, lines),
                  quote->by);
      }
    }
  }

  void paragraph(const Area area, const int font, const EpdFontFamily::Style style,
                 const std::vector<std::string>& lines, const std::string& by) const {
    const int lineHeight = r_.getLineHeight(font);
    const int byHeight = by.empty() ? 0 : r_.getLineHeight(SANS_10) + GAP;
    int y = area.y + (area.height - static_cast<int>(lines.size()) * lineHeight - byHeight) / 2;
    for (const std::string& line : lines) {
      r_.drawText(font, MARGIN, y, line.c_str(), true, style);
      y += lineHeight;
    }
    if (!by.empty()) r_.drawText(SANS_10, MARGIN, y + GAP, r_.truncatedText(SANS_10, by.c_str(), width_).c_str());
  }
};

}  // namespace

void draw(const GfxRenderer& renderer, const Snapshot& snapshot, const Context& context) {
  renderer.clearScreen();
  const Painter painter(renderer, snapshot, context);
  painter.footer();
  if (!snapshot.loaded) return painter.welcome();
  int y = TOP;
  for (const Block& block : snapshot.layout) {  // parseSnapshot only lets a valid one through
    painter.block(block, {y, block.rows * ROW_HEIGHT});
    y += block.rows * ROW_HEIGHT;
  }
}

}  // namespace dashboard
