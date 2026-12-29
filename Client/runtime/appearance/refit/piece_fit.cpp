#include "piece_fit.hpp"

#include <cstddef>

namespace kcds::runtime::appearance::refit {
namespace {

using Vec3 = std::array<float, 3>;

// How near a simulated vertex lies to the joint it moves, as the game looks for it (metres).
constexpr float kDrivenWithin = 0.01f;

std::vector<Vec3> points_of(const std::vector<float>& positions) {
  std::vector<Vec3> points;
  for (std::size_t at = 0; at + 2 < positions.size(); at += 3) {
    points.push_back({positions[at], positions[at + 1], positions[at + 2]});
  }
  return points;
}

// How a joint she lacks moves: with the simulated vertex that drives it, else as the body beside
// it.
Vec3 joint_shift(const Vec3& place, const SimulatedMesh& simulated, const BodyField& field) {
  float nearest = kDrivenWithin * kDrivenWithin;
  const Vec3* before = nullptr;
  const Vec3* after = nullptr;
  for (std::size_t vertex = 0; vertex < simulated.before.size(); ++vertex) {
    float squared = 0.0f;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const float part = simulated.before[vertex][axis] - place[axis];
      squared += part * part;
    }
    if (squared < nearest) {
      nearest = squared;
      before = &simulated.before[vertex];
      after = &simulated.after[vertex];
    }
  }
  Vec3 shift{};
  if (before) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      shift[axis] = (*after)[axis] - (*before)[axis];
    }
    return shift;
  }
  float distance = 0.0f;
  shift = field.surface_move_at(place, distance);
  const Vec3 move = field.move_at({place[0] + shift[0], place[1] + shift[1], place[2] + shift[2]});
  for (std::size_t axis = 0; axis < 3; ++axis) {
    shift[axis] += move[axis];
  }
  return shift;
}

}  // namespace

std::vector<std::uint8_t> fit_piece(const std::vector<std::uint8_t>& bytes,
                                    const std::vector<Joint>& her_joints, const BodyField& field,
                                    const FitOptions& options, SimulatedMesh& simulated) {
  SkinFile skin;
  if (!read_skin(bytes, skin)) {
    return {};
  }
  const Carried carried = carry(skin.joints, her_joints);
  const std::vector<float> moved = fit(skin, carried, field, options.lies_on_body);
  std::vector<std::uint8_t> fitted = with_positions(bytes, skin, moved);
  if (fitted.empty()) {
    return {};
  }
  if (options.is_simulated) {
    simulated.before = points_of(skin.positions);
    simulated.after = points_of(moved);
  }
  std::vector<Vec3> shifts(skin.joints.size(), Vec3{});
  for (std::size_t index = 0; index < skin.joints.size(); ++index) {
    if (!carried.hers[index]) {
      const Matrix34& bind = skin.joints[index].bind;
      shifts[index] = joint_shift({bind[3], bind[7], bind[11]}, simulated, field);
    }
  }
  move_joints(fitted, shifts);
  return fitted;
}

}  // namespace kcds::runtime::appearance::refit
