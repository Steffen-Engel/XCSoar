// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright The XCSoar Project

#include "InfoBoxes/Content/Task.hpp"
#include "InfoBoxes/Panel/Panel.hpp"
#include "InfoBoxes/Data.hpp"
#include "Interface.hpp"
#include "Components.hpp"
#include "Task/ProtectedTaskManager.hpp"
#include "Dialogs/Dialogs.h"
#include "Dialogs/Waypoint/WaypointDialogs.hpp"
#include "Engine/Task/Stats/DistanceStat.hpp"
#include "Geo/SpeedVector.hpp"
#include "Engine/Util/Gradient.hpp"
#include "Engine/Waypoint/Waypoint.hpp"
#include "Units/Units.hpp"
#include "Formatter/TimeFormatter.hpp"
#include "Formatter/UserUnits.hpp"
#include "Language/Language.hpp"
#include "Widget/CallbackWidget.hpp"
#include "Renderer/NextArrowRenderer.hpp"
#include "UIGlobals.hpp"
#include "Look/Look.hpp"
#include "ui/canvas/Canvas.hpp"

#include "LogFile.hpp"
#include "Engine/Task/Ordered/OrderedTask.hpp"
#include "Engine/Task/Ordered/Points/StartPoint.hpp"
#include "Engine/Task/TaskManager.hpp"
#include "Engine/GlideSolvers/MacCready.hpp"
#include "Task/ObservationZones/LineSectorZone.hpp"
#include "GlideSolvers/GlideState.hpp"
#include "NMEA/Aircraft.hpp"
#include "Formatter/UserUnits.hpp"
#include "Geo/Math.hpp"
#include "BackendComponents.hpp"
#include "DataComponents.hpp"
#include "Geo/GeoVector.hpp"

#include <algorithm>
#include <cmath>
#include <string>

static void
UpdateStartOpenInfobox(InfoBoxData &data, const TimeStamp &projected_start_time_s,
                       bool at_reach_time) noexcept;

/**
 * Return the active waypoint, or nullptr if unavailable.
 */
[[gnu::pure]]
static WaypointPtr
GetActiveWaypoint() noexcept
{
  return (backend_components && backend_components->protected_task_manager)
    ? backend_components->protected_task_manager->GetActiveWaypoint()
    : nullptr;
}

/**
 * Open waypoint details for the active task waypoint.
 *
 * @return true if the dialog was shown, false if no active
 * waypoint or required data components are unavailable
 */
bool
NextWaypointClick() noexcept
{
  auto wp = GetActiveWaypoint();
  if (!wp)
    return false;

  if (!data_components || !data_components->waypoints)
    return false;

  dlgWaypointDetailsShowModal(data_components->waypoints.get(),
                              std::move(wp), false);

  return true;
}

void
UpdateInfoBoxBearing(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!task_stats.task_valid || !vector_remaining.IsValid() ||
      vector_remaining.distance <= 10) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValue(vector_remaining.bearing);
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);
}

void
UpdateInfoBoxBearingDiff(InfoBoxData &data) noexcept
{
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!basic.track_available || !task_stats.task_valid ||
      !vector_remaining.IsValid() || vector_remaining.distance <= 10) {
    data.SetInvalid();
    return;
  }

  Angle Value = vector_remaining.bearing - basic.track;
  data.SetValueFromBearingDifference(Value);
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);
}

void
UpdateInfoBoxSpeedVMG(InfoBoxData &data) noexcept
{
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!basic.track_available || !basic.ground_speed_available ||
      !task_stats.task_valid || !vector_remaining.IsValid() ||
      vector_remaining.distance <= 10) {
    data.SetInvalid();
    return;
  }

  const SpeedVector ground_velocity{basic.track, basic.ground_speed};
  auto vmg = ground_velocity.ComponentAlong(vector_remaining.bearing);

  /* no decimals: the value is noisy enough that a tenth of a unit
     would only flicker; and flying abeam should read "0", not
     alternate with "-0" */
  if (std::abs(Units::ToUserSpeed(vmg)) < 0.5)
    vmg = 0;

  data.SetValueFromSpeed(vmg, false);
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);
}

void
UpdateInfoBoxRadial(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!task_stats.task_valid || !vector_remaining.IsValid() ||
      vector_remaining.distance <= 10) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValue(vector_remaining.bearing.Reciprocal());
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);

  data.SetCommentFromDistance(vector_remaining.distance);
}

void
InfoBoxContentNextWaypoint::Update(InfoBoxData &data) noexcept
{
  // use proper non-terminal next task stats

  const auto way_point = GetActiveWaypoint();

  if (!way_point) {
    data.SetTitle(_("Next"));
    data.SetInvalid();
    return;
  }

  data.SetTitle(way_point->name.c_str());

  // Set Comment
  if (way_point->radio_frequency.IsDefined()) {
    const unsigned freq = way_point->radio_frequency.GetKiloHertz();
    data.FmtComment("{}.{:03} {}",
                    freq / 1000, freq % 1000, way_point->comment);
  }
  else
    data.SetComment(way_point->comment.c_str());

  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GlideResult &solution_remaining =
    task_stats.current_leg.solution_remaining;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!basic.track_available || !task_stats.task_valid ||
      !vector_remaining.IsValid()) {
    data.SetValueInvalid();
    return;
  }

  // Set Value
  Angle Value = vector_remaining.bearing - basic.track;
  data.SetValueFromBearingDifference(Value);

  // Set Color (blue/black)
  data.SetValueColor(solution_remaining.IsFinalGlide() ? 2 : 0);
}


void
UpdateInfoBoxNextDistance(InfoBoxData &data) noexcept
{
  const auto way_point = GetActiveWaypoint();

  // Set title
  if (!way_point)
    data.SetTitle(_("WP Dist"));
  else
    data.SetTitle(way_point->name.c_str());

  // use proper non-terminal next task stats

  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;
  if (!task_stats.task_valid || !vector_remaining.IsValid()) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValueFromDistance(vector_remaining.distance);
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);

  if (basic.track_available) {
    Angle bd = vector_remaining.bearing - basic.track;
    data.SetCommentFromBearingDifference(bd);
  } else
    data.SetCommentInvalid();
}

void
UpdateInfoBoxNextDistanceNominal(InfoBoxData &data) noexcept
{
  const auto way_point = GetActiveWaypoint();

  if (!way_point) {
    data.SetInvalid();
    return;
  }

  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  if (!task_stats.task_valid || !basic.location_available) {
      data.SetInvalid();
      return;
  }

  const GeoVector vector(basic.location, way_point->location);

  if (!vector.IsValid()) {
      data.SetInvalid();
      return;
  }

  // Set Value
  data.SetValueFromDistance(vector.distance);
  data.SetValueColor(task_stats.inside_oz ? 3 : 0);
  data.SetComment(vector.bearing);
}

void
UpdateInfoBoxNextETE(InfoBoxData &data) noexcept
{
  // use proper non-terminal next task stats

  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || !task_stats.current_leg.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  assert(task_stats.current_leg.time_remaining_now.count() >= 0);

  data.SetValueFromTimeTwoLines(task_stats.current_leg.time_remaining_now);
}

void
UpdateInfoBoxNextETA(InfoBoxData &data) noexcept
{
  // use proper non-terminal next task stats

  const auto &task_stats = CommonInterface::Calculated().task_stats;
  const BrokenTime &now_local = CommonInterface::Calculated().date_time_local;

  if (!task_stats.task_valid || !task_stats.current_leg.IsAchievable() ||
      !now_local.IsPlausible()) {
    data.SetInvalid();
    return;
  }

  const BrokenTime t = now_local +
    std::chrono::duration_cast<std::chrono::seconds>(task_stats.current_leg.solution_remaining.time_elapsed);

  // Set Value
  data.FmtValue("{:02}:{:02}", t.hour, t.minute);

  // Set Comment
  data.FmtComment("{:02}", t.second);
}

static void
SetValueFromAltDiff(InfoBoxData &data, const TaskStats &task_stats,
                    const GlideResult &solution)
{
  if (!task_stats.task_valid || !solution.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  const auto &settings = CommonInterface::GetComputerSettings();
  auto altitude_difference =
    solution.SelectAltitudeDifference(settings.task.glide);
  data.SetValueFromArrival(altitude_difference);
}

void
UpdateInfoBoxNextAltitudeDiff(InfoBoxData &data) noexcept
{
  // pilots want this to be assuming terminal flight to this wp

  const auto &task_stats = CommonInterface::Calculated().task_stats;
  const auto &next_solution = task_stats.current_leg.solution_remaining;

  SetValueFromAltDiff(data, task_stats, next_solution);
}

void
UpdateInfoBoxNextMC0AltitudeDiff(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  SetValueFromAltDiff(data, task_stats,
                      task_stats.current_leg.solution_mc0);
}

void
UpdateInfoBoxNextAltitudeRequire(InfoBoxData &data) noexcept
{
  // pilots want this to be assuming terminal flight to this wp

  const auto &task_stats = CommonInterface::Calculated().task_stats;
  const auto &next_solution = task_stats.current_leg.solution_remaining;
  if (!task_stats.task_valid || !next_solution.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromAltitude(next_solution.GetRequiredAltitude());
}

void
UpdateInfoBoxNextAltitudeArrival(InfoBoxData &data) noexcept
{
  // pilots want this to be assuming terminal flight to this wp

  const auto &basic = CommonInterface::Basic();
  const auto &task_stats = CommonInterface::Calculated().task_stats;
  const auto next_solution = task_stats.current_leg.solution_remaining;
  if (!basic.NavAltitudeAvailable() ||
      !task_stats.task_valid || !next_solution.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromAltitude(next_solution.GetArrivalAltitude(basic.nav_altitude));
}


void
UpdateInfoBoxNextGR(InfoBoxData &data) noexcept
{
  // pilots want this to be assuming terminal flight to this wp, and this
  // is what current_leg gradient does.

  if (!CommonInterface::Calculated().task_stats.task_valid) {
    data.SetInvalid();
    return;
  }

  auto gradient = CommonInterface::Calculated().task_stats.current_leg.gradient;

  if (gradient <= 0) {
    data.SetValue("+++");
    return;
  }
  if (::GradientValid(gradient)) {
    data.SetValueFromGlideRatio(gradient);
  } else {
    data.SetInvalid();
  }
}

void
UpdateInfoBoxFinalDistance(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.task_stats;

  if (!task_stats.task_valid ||
      !task_stats.current_leg.vector_remaining.IsValid() ||
      !task_stats.total.remaining.IsDefined()) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValueFromDistance(task_stats.task_finished
                            ? task_stats.current_leg.vector_remaining.distance
                            : task_stats.total.remaining.GetDistance());
}

void
UpdateInfoBoxFinalETE(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  if (!task_stats.task_valid || !task_stats.total.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  assert(task_stats.total.time_remaining_now.count() >= 0);

  data.SetValueFromTimeTwoLines(task_stats.total.time_remaining_now);
}

void
UpdateInfoBoxFinalETA(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const BrokenTime &now_local = CommonInterface::Calculated().date_time_local;

  if (!task_stats.task_valid || !task_stats.total.IsAchievable() ||
      !now_local.IsPlausible()) {
    data.SetInvalid();
    return;
  }

  const BrokenTime t = now_local +
    std::chrono::duration_cast<std::chrono::seconds>(task_stats.total.solution_remaining.time_elapsed);

  // Set Value
  data.FmtValue("{:02}:{:02}", t.hour, t.minute);

  // Set Comment
  data.FmtComment("{:02}", t.second);
}

void
UpdateInfoBoxFinalAltitudeDiff(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  SetValueFromAltDiff(data, task_stats, task_stats.total.solution_remaining);
}

void
UpdateInfoBoxFinalMC0AltitudeDiff(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  SetValueFromAltDiff(data, task_stats,
                      task_stats.total.solution_mc0);
}

void
UpdateInfoBoxFinalAltitudeRequire(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid ||
      !task_stats.total.solution_remaining.IsOk()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromAltitude(task_stats.total.solution_remaining.GetRequiredAltitude());
}

void
UpdateInfoBoxTaskSpeed(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || !task_stats.total.travelled.IsDefined()) {
    data.SetInvalid();
    return;
  }

  // Set Value and unit
  data.SetValueFromTaskSpeed(task_stats.total.travelled.GetSpeed());
}

void
UpdateInfoBoxTaskSpeedLeg(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || !task_stats.current_leg.travelled.IsDefined()) {
    data.SetInvalid();
    return;
  }

  // Set Value and unit
  data.SetValueFromTaskSpeed(task_stats.current_leg.travelled.GetSpeed());
}

void
UpdateInfoBoxTaskSpeedAchieved(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid ||
      !task_stats.total.remaining_effective.IsDefined()) {
    data.SetInvalid();
    return;
  }

  // Set Value and unit
  data.SetValueFromTaskSpeed(task_stats.total.remaining_effective.GetSpeed());
}

void
UpdateInfoBoxTaskSpeedInstant(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || task_stats.inst_speed_fast < 0 ||
      task_stats.inst_speed_slow < 0) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValueFromTaskSpeed(task_stats.inst_speed_fast);

  // Add slow filtered task speed as comment item
  data.SetCommentFromTaskSpeed(task_stats.inst_speed_slow, false);
}

void
UpdateInfoBoxTaskSpeedHour(InfoBoxData &data) noexcept
{
  const WindowStats &window =
    CommonInterface::Calculated().task_stats.last_hour;
  if (!window.IsDefined()) {
    data.SetInvalid();
    return;
  }

  // Set Value and unit
  data.SetValueFromTaskSpeed(window.speed);
}

void
UpdateInfoBoxTaskSpeedEst(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || !task_stats.total.planned.IsDefined() ||
      !task_stats.total.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  // Set Value and unit
  data.SetValueFromTaskSpeed(task_stats.total.planned.GetSpeed());
}

void
UpdateInfoBoxFinalGR(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid) {
    data.SetInvalid();
    return;
  }

  auto gradient = task_stats.total.gradient;

  if (gradient <= 0) {
    data.SetValue("+++");
    return;
  }
  if (::GradientValid(gradient))
    data.SetValueFromGlideRatio(gradient);
  else
    data.SetInvalid();
}

void
UpdateInfoBoxTaskAATime(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const CommonStats &common_stats = calculated.common_stats;

  if (!task_stats.has_targets ||
      !task_stats.total.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromTimeTwoLines(common_stats.aat_time_remaining);
  data.SetValueColor(common_stats.aat_time_remaining.count() < 0 ? 1 : 0);
}

void
UpdateInfoBoxTaskAATimeDelta(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const CommonStats &common_stats = calculated.common_stats;

  if (!task_stats.has_targets ||
      !task_stats.total.IsAchievable()) {
    data.SetInvalid();
    return;
  }

  assert(task_stats.total.time_remaining_start.count() >= 0);

  auto diff = task_stats.total.time_remaining_start -
    common_stats.aat_time_remaining;

  data.SetValueFromTimeTwoLines(diff);
  // Set Color (red/blue/black)
  data.SetValueColor(diff.count() < 0 ? 1 :
                     task_stats.total.time_remaining_start >
                     common_stats.aat_time_remaining + std::chrono::minutes{5} ? 2 : 0);
}

void
UpdateInfoBoxTaskAADistance(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const MapSettings &map_settings = CommonInterface::GetMapSettings();

  if (!task_stats.has_targets ||
      !task_stats.total.planned.IsDefined()) {
    data.SetInvalid();
    data.SetCommentInvalid();
    data.SetAllColors(0);
    return;
  }

  // Set Value
  double distance = task_stats.total.planned.GetDistance();
  data.SetValueFromDistance(distance);

  if (map_settings.show_95_percent_rule_helpers) {
    double fractionTotal = distance / task_stats.distance_max_total;
    data.SetCommentFromPercent(fractionTotal*100.0);

    if (fractionTotal > 0.95) data.SetAllColors(3);       // green
    else if (fractionTotal > 0.85) data.SetAllColors(4);  // yellow
    else data.SetAllColors(0);                            // normal
  }
  else {
    data.SetCommentInvalid();
    data.SetAllColors(0);
  }
}

void
UpdateInfoBoxTaskAADistanceMax(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const MapSettings &map_settings = CommonInterface::GetMapSettings();

  if (!task_stats.has_targets) {
    data.SetInvalid();
    data.SetCommentInvalid();
    return;
  }

  // Set Value
  data.SetValueFromDistance(task_stats.distance_max);

  if (map_settings.show_95_percent_rule_helpers) {
    auto distance = FormatUserDistanceSmart(0.95*task_stats.distance_max_total);
    auto comment = std::string("95% ") + distance.data();
    data.SetComment(comment.data());
  }
  else {
    data.SetCommentInvalid();
  }
}

void
UpdateInfoBoxTaskAADistanceMin(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;

  if (!task_stats.has_targets) {
    data.SetInvalid();
    return;
  }

  // Set Value
  data.SetValueFromDistance(task_stats.distance_min);
}

void
UpdateInfoBoxTaskAASpeed(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const CommonStats &common_stats = calculated.common_stats;

  if (!task_stats.has_targets || common_stats.aat_speed_target <= 0) {
    data.SetInvalid();
    return;
  }

  // Set Value and units
  data.SetValueFromTaskSpeed(common_stats.aat_speed_target);
}

void
UpdateInfoBoxTaskAASpeedMax(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const CommonStats &common_stats = calculated.common_stats;

  if (!task_stats.has_targets || common_stats.aat_speed_max <= 0) {
    data.SetInvalid();
    return;
  }

  // Set Value and units
  data.SetValueFromTaskSpeed(common_stats.aat_speed_max);
}

void
UpdateInfoBoxTaskAASpeedMin(InfoBoxData &data) noexcept
{
  const auto &calculated = CommonInterface::Calculated();
  const TaskStats &task_stats = calculated.ordered_task_stats;
  const CommonStats &common_stats = calculated.common_stats;

  if (!task_stats.has_targets ||
      !task_stats.task_valid || common_stats.aat_speed_min <= 0) {
    data.SetInvalid();
    return;
  }

  // Set Value and units
  data.SetValueFromTaskSpeed(common_stats.aat_speed_min);
}

void
UpdateInfoBoxTaskTimeUnderMaxHeight(InfoBoxData &data) noexcept
{
  if (!backend_components || !backend_components->protected_task_manager) {
    data.SetInvalid();
    return;
  }

  const auto &calculated = CommonInterface::Calculated();
  const auto &task_stats = calculated.ordered_task_stats;
  const auto &common_stats = calculated.common_stats;
  const double maxheight = backend_components->protected_task_manager->GetOrderedTaskSettings().start_constraints.max_height;

  if (!task_stats.task_valid || maxheight <= 0
      || !common_stats.TimeUnderStartMaxHeight.IsDefined()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromTimeTwoLines(CommonInterface::Basic().time -
                                common_stats.TimeUnderStartMaxHeight);
  data.SetComment(_("Time Below"));
}

static bool
VmgDuration(const DistanceStat &remaining, FloatDuration &duration) noexcept
{
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  if (!basic.ground_speed_available || !task_stats.task_valid ||
      !remaining.IsDefined() || basic.ground_speed <= 0)
    return false;

  duration = FloatDuration{remaining.GetDistance() / basic.ground_speed};
  return true;
}

void
UpdateInfoBoxNextETEVMG(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  FloatDuration duration;
  if (!VmgDuration(task_stats.current_leg.remaining, duration)) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromTimeTwoLines(duration);
}

void
UpdateInfoBoxNextETAVMG(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  FloatDuration duration;
  if (!VmgDuration(task_stats.current_leg.remaining, duration)) {
    data.SetInvalid();
    return;
  }

  const BrokenTime &now_local = CommonInterface::Calculated().date_time_local;
  if (now_local.IsPlausible()) {
    const std::chrono::seconds dd{long(duration.count())};
    const BrokenTime t = now_local + dd;
    data.FmtValue("{:02}:{:02}", t.hour, t.minute);
    data.FmtComment("{:02}", t.second);
  }
}

void
UpdateInfoBoxFinalETEVMG(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;

  FloatDuration duration;
  if (!VmgDuration(task_stats.total.remaining, duration)) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromTimeTwoLines(duration);
}

void
UpdateInfoBoxCruiseEfficiency(InfoBoxData &data) noexcept
{
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  if (!task_stats.task_valid || !task_stats.start.HasStarted()) {
    data.SetInvalid();
    return;
  }

  data.SetValueFromPercent(task_stats.cruise_efficiency*100);
  data.SetCommentFromVerticalSpeed(task_stats.effective_mc, false);
}

void
InfoBoxContentCruiseEfficiency::Update(InfoBoxData &data) noexcept
{
  UpdateInfoBoxCruiseEfficiency(data);
}

bool
InfoBoxContentCruiseEfficiency::HandleClick() noexcept
{
  dlgStatusShowModal(2);
  return true;
}

[[gnu::const]]
static int
SignedSecondsUntil(TimeStamp from, FineTime until) noexcept
{
  if (!until.IsValid())
    return 0;

  const FloatDuration d = TimeStamp{until} - from;
  return static_cast<int>(d.count());
}

static void
FormatCountdownSignedMMSS(InfoBoxData &data, int seconds) noexcept
{
  const bool neg = seconds < 0;
  const long long mag = neg ? -(long long)seconds : (long long)seconds;
  const unsigned clamped =
      (unsigned)std::min(std::max(mag, 0LL), 99999LL);
  const unsigned m = clamped / 60u;
  const unsigned s = clamped % 60u;
  data.FmtValue("{}{:d}:{:02}", neg ? "-" : "", m, s);
}

/**
 * Time to the start along the current ordered-task leg; same basis as
 * #UpdateInfoBoxStartOpenArrival (MacCready leg when OK, else distance / GS).
 */
static bool
TryLegEtaToStartForStartReach(FloatDuration &out_eta) noexcept
{
  const TaskStats &task_stats =
      CommonInterface::Calculated().ordered_task_stats;
  const GlideResult &current_remaining =
      task_stats.current_leg.solution_remaining;
  const NMEAInfo &basic = CommonInterface::Basic();

  if (current_remaining.IsOk()) {
    out_eta = current_remaining.time_elapsed;
    return true;
  }

  const GeoVector &vr = task_stats.current_leg.vector_remaining;
  if (!vr.IsValid() || !basic.ground_speed_available || basic.ground_speed <= 1)
    return false;

  static constexpr double k_max_eta_s = 6 * 3600;
  const double t = vr.distance / basic.ground_speed;
  if (t <= 0 || t >= k_max_eta_s)
    return false;

  out_eta = FloatDuration{t};
  return true;
}

enum class StartGateComment {
  NONE,
  TOO_EARLY,
  CAN_START,
  TOO_LATE,
};

static StartGateComment
StartGateCommentAt(const TimeSpan &window, FineTime when) noexcept
{
  if (!when.IsValid())
    return StartGateComment::NONE;

  if (!window.HasBegun(when))
    return StartGateComment::TOO_EARLY;

  if (window.HasEnded(when))
    return StartGateComment::TOO_LATE;

  return StartGateComment::CAN_START;
}

static void
ApplyStartOpenGateNowStyle(InfoBoxData &data,
                           StartGateComment state) noexcept
{
  data.SetCommentColor(0);

  switch (state) {
  case StartGateComment::TOO_EARLY:
    data.SetComment(_("Waiting"));
    data.SetValueColor(2);
    break;
  case StartGateComment::CAN_START:
    data.SetComment(_("Open"));
    data.SetValueColor(3);
    break;
  case StartGateComment::TOO_LATE:
    data.SetComment(_("Closed"));
    data.SetValueColor(1);
    break;
  default:
    data.SetCommentInvalid();
    data.SetValueColor(0);
    break;
  }
}

static void
ApplyStartGateReachStyle(InfoBoxData &data,
                         StartGateComment state) noexcept
{
  data.SetCommentColor(0);

  switch (state) {
  case StartGateComment::TOO_EARLY:
    data.SetComment(C_("Status", "Too early"));
    data.SetValueColor(2);
    break;
  case StartGateComment::CAN_START:
    data.SetComment(C_("Status", "Can start"));
    data.SetValueColor(3);
    break;
  case StartGateComment::TOO_LATE:
    data.SetComment(C_("Status", "Too late"));
    data.SetValueColor(1);
    break;
  default:
    data.SetCommentInvalid();
    data.SetValueColor(0);
    break;
  }
}

void
UpdateInfoBoxStartOpen(InfoBoxData &data) noexcept
{
  const auto now_s = CommonInterface::Basic().time;
  UpdateStartOpenInfobox(data, now_s, false);
}

void
InfoBoxContentStartOpen::Update(InfoBoxData &data) noexcept
{
  UpdateInfoBoxStartOpen(data);
}

bool
InfoBoxContentStartOpen::HandleClick() noexcept
{
  dlgStatusShowModal(3);
  return true;
}

/**
 * @param projected_start_time_s gate reference for Start open (current time);
 *     ignored for Start reach (value is leg time to the start line).
 * @param at_reach_time true for Start reach.
 */
static void
UpdateStartOpenInfobox(InfoBoxData &data, const TimeStamp &projected_start_time_s,
                       bool at_reach_time) noexcept
{
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().ordered_task_stats;
  const CommonStats &common_stats = CommonInterface::Calculated().common_stats;

  const TimeSpan &task_open_span = common_stats.start_open_time_span;
  const TimeSpan &pev_open_span = common_stats.pev_start_time_span;

  // give priority to PEV window
  const bool have_pev_start = pev_open_span.IsDefined();
  const TimeSpan &eff_start_window = have_pev_start ? pev_open_span : task_open_span;

  /* reset color that may have been set by a previous call */
  data.SetValueColor(0);
  data.SetCommentColor(0);

  if (!basic.time_available || !task_stats.task_valid ||
      common_stats.ordered_summary.active != 0 ||
      !eff_start_window.IsDefined()) {
    data.SetInvalid();
    if (at_reach_time)
      data.SetTitle(_("Start reach"));
    else {
      /* Title is StaticString<32> (31 bytes + NUL). */
      data.SetTitle(C_("InfoBox", "Start unknown"));
    }
    return;
  }

  const FineTime projected_start_time{projected_start_time_s};

  if (at_reach_time) {
    FloatDuration leg_eta{};
    if (!TryLegEtaToStartForStartReach(leg_eta)) {
      data.SetInvalid();
      data.SetTitle(_("Start reach"));
      return;
    }

    const int leg_sec = static_cast<int>(std::lround(leg_eta.count()));
    FormatCountdownSignedMMSS(data, leg_sec);

    const FineTime at_arrival{basic.time + leg_eta};
    ApplyStartGateReachStyle(data,
                             StartGateCommentAt(eff_start_window, at_arrival));
    return;
  }

  data.SetTitle(_("Start open"));

  const StartGateComment gate_now =
      StartGateCommentAt(eff_start_window, projected_start_time);

  if (!eff_start_window.HasBegun(projected_start_time)) {
    const int sec = eff_start_window.GetStart().IsValid()
                        ? SignedSecondsUntil(projected_start_time_s,
                                               eff_start_window.GetStart())
                        : 0;
    FormatCountdownSignedMMSS(data, sec);
    ApplyStartOpenGateNowStyle(data, gate_now);
  } else if (!eff_start_window.HasEnded(projected_start_time)) {
    if (eff_start_window.GetEnd().IsValid()) {
      const int sec = SignedSecondsUntil(projected_start_time_s,
                                         eff_start_window.GetEnd());
      FormatCountdownSignedMMSS(data, sec);
    } else
      data.SetValueInvalid();

    ApplyStartOpenGateNowStyle(data, gate_now);
  } else {
    const int sec = eff_start_window.GetEnd().IsValid()
                        ? SignedSecondsUntil(projected_start_time_s,
                                             eff_start_window.GetEnd())
                        : 0;
    FormatCountdownSignedMMSS(data, sec);
    ApplyStartOpenGateNowStyle(data, gate_now);
  }
}

void
UpdateInfoBoxStartOpenArrival(InfoBoxData &data) noexcept
{
  const NMEAInfo &basic = CommonInterface::Basic();
  if (!basic.time_available) {
    data.SetValueColor(0);
    data.SetInvalid();
    return;
  }

  UpdateStartOpenInfobox(data, basic.time, true);
}

void
InfoBoxContentStartOpenArrival::Update(InfoBoxData &data) noexcept
{
  UpdateInfoBoxStartOpenArrival(data);
}

bool
InfoBoxContentStartOpenArrival::HandleClick() noexcept
{
  dlgStatusShowModal(3);
  return true;
}

/*
 * The StartlineDistance infobox contains information about distance and arrival altitudes at the startline
 * This function updates the text fields in the infobox.
 */
void
InfoBoxStartlineDistance::Update(InfoBoxData &data) noexcept
{
static int count = 0;
  data.SetCustom(count++);
}

/*
 * The StartlineDistance infobox contains information about distance and arrival altitudes at the startline
 * This function renders the arrow.
 */
void
InfoBoxStartlineDistance::OnCustomPaint(Canvas &canvas, const PixelRect &rc) noexcept
{
#define ALT_RED 0
#define ALT_YELLOW -50
#define ALT_GREEN -100

  const Look &look = UIGlobals::GetLook();
  const double max_speed = backend_components->protected_task_manager != nullptr ? backend_components->protected_task_manager->GetOrderedTaskSettings().start_constraints.max_speed : 0;
  const double startline_alt = backend_components->protected_task_manager != nullptr ? backend_components->protected_task_manager->GetOrderedTaskSettings().start_constraints.max_height : 0;


  // get the data to be displayed
  StaticString<32> text1, text2, text3;
  text1 = "---";
  text2 = "---";
  text3 = "---";

  Color color1, color2, color3;
  color1 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);;
  color2 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);;
  color3 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);;

#ifdef mid_value_font
  canvas.Select(look.info_box.mid_value_font);
#endif


  const auto way_point =
      backend_components->protected_task_manager != nullptr ? backend_components->protected_task_manager->GetActiveWaypoint() :
                                          nullptr;


  if (backend_components->protected_task_manager != nullptr) {
    ProtectedTaskManager::Lease task_manager(*backend_components->protected_task_manager);
    const OrderedTask &task = task_manager->GetOrderedTask();

    if (task.TaskSize() > 0) {
      const OrderedTaskPoint &start = task.GetTaskPoint(0);
      const StartPoint *taskpoint_start;

      taskpoint_start =
          start.GetType() == TaskPointType::START ? (const StartPoint *)&start :
                                                    nullptr;

      if (taskpoint_start != nullptr) {
        if ((taskpoint_start->GetObservationZone().GetShape() == ObservationZone::Shape::LINE)
            || (taskpoint_start->GetObservationZone().GetShape() == ObservationZone::Shape::BGA_START)) {
          const MoreData &basic = CommonInterface::Basic();
          const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
          const GlideResult next_solution = task_stats.current_leg.solution_remaining;
          if (!basic.NavAltitudeAvailable() || !task_stats.task_valid
              || !next_solution.IsAchievable()) {
          }
          else {

            // calculate arrival height at start line
            double speed = max_speed + next_solution.head_wind;

            const AircraftState state = ToAircraftState(CommonInterface::Basic(), CommonInterface::Calculated());

//            GeoVector to_startline = start.GetNextLegVector();
//            // the actual distance to the start line
//            to_startline.distance = ProjectedDistance(state.location, to_startline.EndPoint(state.location), start.GetLocation());
//
//            LogDebug("%f", to_startline.distance);

            const GlideState gs = GlideState::Remaining(start, state, startline_alt);
            GlideSettings settings;
            settings.SetDefaults();
            MacCready mc(settings, CommonInterface::GetComputerSettings().polar.glide_polar_task);

            // all data collected to calculate arrival altitudes at start line
            GlideResult solve = mc.SolveGlide(gs, speed, false);
            double alt_vmax = solve.altitude_difference;
            double alt_MCact = mc.SolveGlide(gs, CommonInterface::Calculated().common_stats.V_block, false).altitude_difference;

            // now fill the text for the fields
            StaticString<32> buffer, buffer2;
            FormatUserDistance(task_stats.current_leg.vector_remaining.distance, buffer.buffer(), true, 2);
            text1.Format("%s", buffer.c_str());

            FormatUserAltitude(startline_alt+alt_MCact, buffer.buffer(), true);
            FormatUserSpeed(CommonInterface::Calculated().common_stats.V_block, buffer2.buffer(), !true);
            text2.Format("%s @ %s", buffer.c_str(), buffer2.c_str());

            FormatUserAltitude(startline_alt+alt_vmax, buffer.buffer(), true);
            FormatUserSpeed(speed, buffer2.buffer(), !true);
            text3.Format("%s @ %s", buffer.c_str(), buffer2.c_str());

            color1 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);

            if (alt_MCact > ALT_RED)
              color2 = COLOR_RED;
            else if (alt_MCact > ALT_YELLOW)
              color2 = COLOR_YELLOW;
            else if (alt_MCact > ALT_GREEN)
              color2 = COLOR_GREEN;
            else
              color2 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);

            if (alt_vmax > ALT_RED)
              color3 = COLOR_RED;
            else if (alt_vmax > ALT_YELLOW)
              color3 = COLOR_YELLOW;
            else if (alt_vmax > ALT_GREEN)
              color3 = COLOR_GREEN;
            else
              color3 = (look.info_box.inverse ? COLOR_BLACK : COLOR_WHITE);
          }
        }
      }

    }
  }
  else {
  }


  const auto center = rc.GetCenter();

  int w = rc.GetWidth();
  int h = rc.GetHeight()+5;

  int strip_h = h/3;
  int l = center.x-w/2;
  int r = center.x+w/2+1;

  int y1 = center.y-strip_h*3/2;
  int y2 = center.y-strip_h*1/2;
  int y3 = center.y+strip_h*1/2;
  int y4 = center.y+strip_h*3/2+1;

  int text_y1 = (y1+y2)/2-(canvas.GetFontHeight()/2);
  int text_y2 = (y2+y3)/2-(canvas.GetFontHeight()/2);
  int text_y3 = (y3+y4)/2-(canvas.GetFontHeight()/2);


  // upper line for distance to startline
  canvas.DrawFilledRectangle({l,  y1, r, y2}, color1);
  canvas.SetTextColor((color1==COLOR_BLACK) ? COLOR_WHITE : COLOR_BLACK);
  canvas.DrawText({center.x-(int)canvas.CalcTextWidth(text1)/2, text_y1}, text1);

  // middle line for arrival altitude at actual MC
  canvas.DrawFilledRectangle({l,  y2, r, y3}, color2);
  canvas.SetTextColor((color2==COLOR_BLACK) ? COLOR_WHITE : COLOR_BLACK);
  canvas.DrawText({center.x-(int)canvas.CalcTextWidth(text2)/2, text_y2}, text2);

  // bottom line for arrival altitude at maximum allowed speed
  canvas.DrawFilledRectangle({l,  y3, r, y4}, color3);
  canvas.SetTextColor((color3==COLOR_BLACK) ? COLOR_WHITE : COLOR_BLACK);
  canvas.DrawText({(int)center.x-(int)canvas.CalcTextWidth(text3)/2, text_y3}, text3);

}




/*
 * The NextArrow infobox contains an arrow pointing at the next waypoint.
 * This function updates the text fields in the infobox.
 */
void
InfoBoxContentNextArrow::Update(InfoBoxData &data) noexcept
{
  // use proper non-terminal next task stats
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;

  // Check if data is valid
  bool distance_valid = task_stats.task_valid && vector_remaining.IsValid();
  bool angle_valid = distance_valid && basic.track_available;

  // Set title. Use waypoint name if available.
  const auto way_point = GetActiveWaypoint();
  if (!way_point)
    data.SetTitle(_("Next arrow"));
  else
    data.SetTitle(way_point->name.c_str());

  // Set value
  if (angle_valid)
    // Enables OnCustomPaint
    // TODO: use an appropriate digest
    data.SetCustom(basic.track_available.ToInteger());
  else
    data.SetInvalid();

  // Set comment
  if (distance_valid)
    data.SetCommentFromDistance(vector_remaining.distance);
  else
    data.SetCommentInvalid();
}

/*
 * The NextArrow infobox contains an arrow pointing at the next waypoint.
 * This function renders the arrow.
 */
void
InfoBoxContentNextArrow::OnCustomPaint(Canvas &canvas,
                                       const PixelRect &rc) noexcept
{
  // use proper non-terminal next task stats
  const NMEAInfo &basic = CommonInterface::Basic();
  const TaskStats &task_stats = CommonInterface::Calculated().task_stats;
  const GeoVector &vector_remaining = task_stats.current_leg.vector_remaining;

  // We exit immediately if this function is called when all data isn't
  // available. This can happen e.g. while state is being changed.
  if (!task_stats.task_valid
      || !vector_remaining.IsValid()
      || !basic.track_available)
    return;

  Angle bd = vector_remaining.bearing - basic.track;

  NextArrowRenderer renderer(UIGlobals::GetLook().next_arrow_info_box);
  renderer.DrawArrow(canvas, rc, bd);
}

/*
 * This infobox shows either AAT dT + ETA, or only ETA depending on task type
 */
void
UpdateInfoTaskETAorAATdT(InfoBoxData& data) noexcept
{
  const auto& calculated = CommonInterface::Calculated();
  const TaskStats& task_stats = calculated.ordered_task_stats;

  // Always call the ETA infobox function. If task is AAT, the value of
  // ETA infobox will be used as the comment of AATdT infobox
  UpdateInfoBoxFinalETA(data);
  if (task_stats.has_targets) { // Is AAT
    // save the HH:MM ETA to use it as a comment of AATdT infobox
    auto eta_text = data.value;
    UpdateInfoBoxTaskAATimeDelta(data);
    data.SetComment(eta_text);

    data.SetTitle(_("AAT delta time"));
  } else
    data.SetTitle(_("Task arrival time"));
}
