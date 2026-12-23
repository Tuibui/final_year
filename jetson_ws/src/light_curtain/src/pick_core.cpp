#include "light_curtain/pick_core.hpp"

#include <cctype>
#include <regex>
#include <set>
#include <stdexcept>
#include <utility>

namespace light_curtain
{
namespace
{

void merge(std::vector<Cell> & into, const std::vector<Cell> & from)
{
  for (const auto & cell : from) {
    if (std::find(into.begin(), into.end(), cell) == into.end()) {into.push_back(cell);}
  }
}
}  // namespace

std::string cell_name(const Cell & cell)
{
  const auto part = [](int v) {return v ? std::to_string(v) : std::string("?");};
  return "R" + part(cell.row) + "C" + part(cell.col) + (cell.row && cell.col ? "" : "(outside)");
}

const char * camera_name(Camera camera)
{
  static constexpr const char * kNames[] = {"", "WAITING", "CONFIRMED", "WITHHELD", "MANUAL"};
  return kNames[static_cast<size_t>(camera)];
}

std::vector<Requirement> parse_plan(const std::string & text)
{
  static const std::regex separator(R"([\s,;]+)");
  static const std::regex pattern(R"(R(\d{1,3})C(\d{1,3})(?::(\d{1,4})/(\d{1,4}))?)");
  std::string upper;
  for (unsigned char c : text) {upper += static_cast<char>(std::toupper(c));}
  std::vector<Requirement> plan;
  for (std::sregex_token_iterator it(upper.begin(), upper.end(), separator, -1), end; it != end; ++it) {
    const std::string token = *it;
    if (token.empty()) {continue;}
    std::smatch match;
    if (!std::regex_match(token, match, pattern)) {
      throw std::invalid_argument("bad cell '" + token + "' (use R1C1 or R1C1:3/1)");
    }
    Requirement item;
    item.cell = {std::stoi(match[1]), std::stoi(match[2])};
    if (match[3].matched) {
      item.quantity = std::stoi(match[3]);
      item.per_reach = std::stoi(match[4]);
    }
    if (item.per_reach < 1 || item.per_reach > item.quantity) {
      throw std::invalid_argument("pieces per reach must be 1 to the quantity in '" + token + "'");
    }
    const auto same = std::find_if(plan.begin(), plan.end(),
        [&](const Requirement & r) {return r.cell == item.cell;});
    if (same == plan.end()) {
      plan.push_back(item);
    } else if (!(*same == item)) {
      throw std::invalid_argument("conflicting quantities for " + cell_name(item.cell));
    }
  }
  return plan;
}

std::optional<Visit> ReachTracker::observe(
  const MapResult & result, bool blocked, bool valid, const std::vector<Cell> & live_options)
{
  if (!active_ && !blocked && result.visits.empty() && !result.multiple_hands) {
    return std::nullopt;
  }
  Visit current;
  if (active_) {
    current = *active_;
  } else {
    current.id = next_id_;
    next_id_ = next_id_ % 1000000 + 1;
  }
  const auto take = [&current](const std::vector<Cell> & options) {
      if (current.options.size() == 1 && options.size() == 1 && current.options != options &&
        current.error.empty())
      {
        current.error = "hand entered more than one cell in a single reach";
      }
      merge(current.options, options);
    };
  for (const auto & visit : result.visits) {
    take(visit.options);
    if (current.error.empty()) {current.error = visit.error;}
  }
  take(live_options);
  if (result.multiple_hands) {
    current.error = "multiple hands detected";
  } else if (!valid && current.error.empty()) {
    current.error = "curtain data lost during reach";
  }
  current.note = current.options.size() > 1 ? "reach covers multiple possible cells" : "";
  current.final = valid && !blocked && !result.multiple_hands;
  if (current.final && current.options.empty() && current.error.empty()) {
    current.error = "reach ended without a confirmed cell";
  }
  const bool changed = !active_ || !(*active_ == current);
  if (current.final) {active_.reset();} else {active_ = current;}
  return changed ? std::optional<Visit>(current) : std::nullopt;
}

PickChecker::PickChecker(Clock clock, double alert_seconds)
: clock_(std::move(clock)), alert_seconds_(alert_seconds) {}

void PickChecker::set_plan(const std::vector<Requirement> & plan, int set_number)
{
  plan_ = plan;
  visits_.clear();
  set_number_ = set_number;
  finished_at_.reset();
  shortage_finishes_ = 0;
}

const Requirement * PickChecker::find(const Cell & cell) const
{
  for (const auto & item : plan_) {
    if (item.cell == cell) {return &item;}
  }
  return nullptr;
}

void PickChecker::add(const Visit & visit)
{
  if (plan_.empty()) {return;}
  for (auto & entry : visits_) {
    if (entry.visit.id == visit.id) {
      if (!(entry.visit == visit)) {
        entry.visit = visit;
        entry.updated = clock_();
      }
      return;
    }
  }
  visits_.push_back(
    {visit, clock_(), camera_timeout_ ? Camera::Waiting : Camera::NotUsed, ""});
}

void PickChecker::camera_check(uint32_t visit_id, bool confirmed, const std::string & reason)
{
  for (auto & entry : visits_) {
    if (entry.visit.id == visit_id && entry.camera == Camera::Waiting) {
      entry.camera = confirmed ? Camera::Confirmed : Camera::Withheld;
      entry.camera_reason = reason;
      entry.updated = clock_();
    }
  }
}

bool PickChecker::accept()
{
  const auto judged = report().judged;
  if (judged.empty() || judged.back().verdict != "VERIFY" ||
    judged.back().camera != Camera::Withheld)
  {
    return false;
  }
  visits_.back().camera = Camera::Manual;
  visits_.back().updated = clock_();
  return true;
}

bool PickChecker::waiting_for_camera() const
{
  const auto judged = report().judged;
  return std::any_of(judged.begin(), judged.end(), [](const Judged & j) {
             return j.visit.final && j.verdict == "PICKING";
           });
}

void PickChecker::finish()
{
  finished_at_ = clock_();
  for (const auto & item : report().progress) {
    if (item.remaining()) {
      ++shortage_finishes_;
      return;
    }
  }
}

Judged PickChecker::judge(const Entry & entry, const std::map<Cell, int> & remaining) const
{
  const Visit & visit = entry.visit;
  Camera camera = entry.camera;
  std::string reason = entry.camera_reason;
  if (camera == Camera::Waiting && visit.final && clock_() - entry.updated > *camera_timeout_) {
    camera = Camera::Withheld;
    reason = "no answer from the camera check";
  }
  if (!visit.error.empty()) {return {visit, camera, "ERROR", visit.error};}
  if (visit.options.empty()) {
    return {visit, camera, visit.final ? "VERIFY" : "PICKING", "waiting for a confirmed cell"};
  }
  const auto available = [&remaining](const Cell & cell) {
      const auto it = remaining.find(cell);
      return it != remaining.end() && it->second > 0;
    };
  if (visit.options.size() == 1) {
    const Cell & cell = visit.options.front();
    const auto * item = find(cell);
    if (!item) {return {visit, camera, "ERROR", "wrong cell: " + cell_name(cell)};}
    if (!available(cell)) {
      return {visit, camera, "ERROR", "extra reach to completed cell: " + cell_name(cell)};
    }
    if (!visit.final) {
      return {visit, camera, "PICKING", "withdraw hand to complete this reach"};
    }
    if (camera == Camera::Waiting) {return {visit, camera, "PICKING", "waiting for the camera"};}
    if (camera == Camera::Withheld) {
      return {visit, camera, "VERIFY", "not counted, " + reason + ". Accept it or reach again"};
    }
    return {visit, camera, "OK", "planned pieces credited: " +
      std::to_string(std::min(item->per_reach, remaining.at(cell)))};
  }
  if (std::none_of(visit.options.begin(), visit.options.end(), available)) {
    return {visit, camera, "ERROR", "every possibility includes a wrong or completed cell"};
  }
  return {visit, camera, "VERIFY", visit.note.empty() ? "cell is uncertain; no quantity credited" : visit.note};
}

PickReport PickChecker::report() const
{
  const double now = clock_();
  PickReport out;
  std::map<Cell, int> remaining;
  for (const auto & item : plan_) {remaining[item.cell] = item.quantity;}
  std::set<Cell> wrong, doubt;
  bool error = false, verify = false, picking = false;
  for (const auto & entry : visits_) {
    const Visit & visit = entry.visit;
    const Judged judged = judge(entry, remaining);
    out.judged.push_back(judged);
    out.errors += judged.verdict == "ERROR";
    // Alerts end shortly after the hand leaves. The record stays. A reach that the
    // camera has not confirmed stays visible until it is accepted or another one starts.
    const bool open = visit.final && (judged.verdict == "PICKING" ||
      (judged.verdict == "VERIFY" && judged.camera == Camera::Withheld &&
      visit.options.size() == 1 && &entry == &visits_.back()));
    const bool visible = !visit.final || open || now - entry.updated < alert_seconds_;
    if (visible && judged.verdict != "OK") {
      out.active.push_back(judged);
      error |= judged.verdict == "ERROR";
      verify |= judged.verdict == "VERIFY";
      picking |= judged.verdict == "PICKING";
    }
    if (visit.options.size() == 1) {
      const Cell & cell = visit.options.front();
      const auto it = remaining.find(cell);
      if (judged.verdict == "ERROR" && visible) {
        if (it == remaining.end() || it->second == 0) {wrong.insert(cell);}
      } else if (judged.verdict == "OK" && visit.final) {
        it->second -= std::min(it->second, find(cell)->per_reach);
      }
    } else if (visit.options.size() > 1 && visible) {
      doubt.insert(visit.options.begin(), visit.options.end());
    }
  }
  bool complete = true;
  for (const auto & item : plan_) {
    const int left = remaining[item.cell];
    out.progress.push_back({item, item.quantity - left});
    if (left) {complete = false;} else {out.done.push_back(item.cell);}
  }
  std::sort(out.done.begin(), out.done.end());
  out.wrong.assign(wrong.begin(), wrong.end());
  out.doubt.assign(doubt.begin(), doubt.end());
  out.errors += shortage_finishes_;
  out.shortage_alert = finished_at_ && now - *finished_at_ < alert_seconds_ && !complete;
  out.state = plan_.empty() ? "IDLE" : error || out.shortage_alert ? "ERROR" :
    verify ? "VERIFY" : picking ? "PICKING" : complete ? "OK" : "PICKING";
  return out;
}
}  // namespace light_curtain
