#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace local_coverage_planner_ns {

struct ViewPointSelectionStrategy {
  int rank = 1;

  bool operator==(const ViewPointSelectionStrategy &other) const {
    return rank == other.rank;
  }
  bool operator!=(const ViewPointSelectionStrategy &other) const {
    return rank != other.rank;
  }

  static constexpr ViewPointSelectionStrategy Top1() { return {1}; }
  static constexpr ViewPointSelectionStrategy Top2() { return {2}; }
  static constexpr ViewPointSelectionStrategy Top3() { return {3}; }
  static constexpr ViewPointSelectionStrategy Top4() { return {4}; }
  static constexpr ViewPointSelectionStrategy Top5() { return {5}; }
  static constexpr ViewPointSelectionStrategy Top6() { return {6}; }
};

inline ViewPointSelectionStrategy ParseViewPointSelectionStrategy(
    std::string strategy) {
  std::transform(strategy.begin(), strategy.end(), strategy.begin(),
                 [](unsigned char character) {
                   return static_cast<char>(std::tolower(character));
                 });
  if (strategy.size() >= 4 && strategy.compare(0, 3, "top") == 0) {
    const std::string digits = strategy.substr(3);
    const bool all_digits = !digits.empty() &&
        std::all_of(digits.begin(), digits.end(),
                    [](unsigned char c) { return std::isdigit(c) != 0; });
    if (all_digits && digits[0] != '0') {
      try {
        const int parsed = std::stoi(digits);
        if (parsed >= 1 && parsed <= 100) {
          return ViewPointSelectionStrategy{parsed};
        }
      } catch (const std::out_of_range &) {
      }
    }
  }
  throw std::invalid_argument(
      "Invalid kViewPointSelectionStrategy '" + strategy +
      "'. Expected 'top<K>' with integer K in [1, 100].");
}

inline std::string ViewPointSelectionStrategyName(
    ViewPointSelectionStrategy strategy) {
  return "top" + std::to_string(strategy.rank);
}

inline int RequestedRankForStrategy(ViewPointSelectionStrategy strategy) {
  return strategy.rank;
}

inline bool SortPairInRev(const std::pair<int, int> &a,
                          const std::pair<int, int> &b) {
  return a.first == b.first ? a.second < b.second : a.first > b.first;
}

struct ViewPointSelectionDecision {
  std::size_t eligible_count;
  std::pair<int, int> top1;
  std::optional<std::pair<int, int>> top2;
  std::pair<int, int> selected;
  int requested_rank;
  int selected_rank;
  bool fallback_to_top1;
  bool is_fallback;
  std::optional<int> skipped_id;

  const std::pair<int, int> &SelectedCandidate() const { return selected; }
};

// Queue entries are (marginal gain, viewpoint ID). Sort in place so the
// selected rank also identifies the entry to erase from the working queue.
inline std::optional<ViewPointSelectionDecision> ChooseViewPoint(
    std::vector<std::pair<int, int>> &queue, int threshold,
    ViewPointSelectionStrategy strategy) {
  std::sort(queue.begin(), queue.end(), SortPairInRev);
  const auto first_ineligible = std::find_if(
      queue.begin(), queue.end(),
      [threshold](const auto &candidate) { return candidate.first < threshold; });
  const auto eligible_count =
      static_cast<std::size_t>(first_ineligible - queue.begin());
  if (eligible_count == 0) {
    return std::nullopt;
  }

  const bool has_top2 = eligible_count >= 2;
  const int requested_rank = RequestedRankForStrategy(strategy);
  const int selected_rank =
      std::min(requested_rank, static_cast<int>(eligible_count));
  const bool is_fallback = selected_rank < requested_rank;
  const bool fallback_to_top1 = is_fallback && selected_rank == 1;
  const std::optional<int> skipped_id =
      selected_rank >= 2 ? std::make_optional(queue[0].second) : std::nullopt;

  return ViewPointSelectionDecision{
      eligible_count,
      queue[0],
      has_top2 ? std::make_optional(queue[1]) : std::nullopt,
      queue[static_cast<std::size_t>(selected_rank - 1)],
      requested_rank,
      selected_rank,
      fallback_to_top1,
      is_fallback,
      skipped_id};
}

struct ViewPointXYOffset {
  double dx_m;
  double dy_m;
  double dist_xy_m;
};

inline ViewPointXYOffset CalculateViewPointXYOffset(double top1_x,
                                                     double top1_y,
                                                     double top2_x,
                                                     double top2_y) {
  const double dx_m = top2_x - top1_x;
  const double dy_m = top2_y - top1_y;
  return {dx_m, dy_m, std::hypot(dx_m, dy_m)};
}

} // namespace local_coverage_planner_ns
