// A man's piece fitted to a woman's body with math: the piece changes, not her body or skeleton.
//
// The engine draws a worn piece with the rest pose of the body's own skeleton: a joint that stands
// as it does at rest moves nothing, and the bind pose kept in the piece is not used. A man's piece
// on a woman therefore keeps his shoulders, sleeves and collar where they were on him, although her
// joints lie elsewhere. carry() gives for each joint of the piece the way from its place on him to
// its place on her (her bind times the inverse of the piece's bind). That fits her bone
// lengths but keeps the man's volume: a gambeson stood a few centimetres off her waist and her
// chest pushed through it.
//
// BodyField measures the difference of the two bodies. The male body, carried onto her skeleton the
// same way, is moved along each vertex's normal onto her body (the nearest of her vertices in a
// thin tube around the normal); the moves are smoothed over neighbours. fit() carries each vertex
// of a piece onto her skeleton, then moves it by the mean move of the nearest carried male body
// vertices, fading out away from the body. The result is where the vertex lies on her at rest, the
// space the engine reads it in. Every piece takes the same field, so layers (a gambeson under a
// brigandine) keep their order.
//
// Not everything goes with its joints. The joints of simulated cloth, straps and pouches are none
// of hers: what hangs on them goes as the body's surface beside it goes, and joins what her joints
// hold without a step. A hood or a collar lying on the shoulders goes with them too, not with the
// joints of the spine inside. Last, what came to lie inside her skin or barely off it is brought
// out, layers in the order they had on him.
#pragma once

#include <array>
#include <cstddef>
#include <unordered_map>
#include <vector>

#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit {

// For each joint of a piece the transform that carries its bind pose onto hers, and whether she has
// it; one she lacks takes its nearest ancestor's transform.
struct Carried {
  std::vector<Matrix34> moves;
  std::vector<bool> hers;
};
Carried carry(const std::vector<Joint>& piece_joints, const std::vector<Joint>& her_joints);

struct FieldSettings {
  // The tube around a male body normal in which her body is looked for, and how far along it.
  float tube_radius = 0.03f;
  float reach = 0.15f;
  // Smoothing: neighbours within this distance, this many rounds.
  float smooth_radius = 0.04f;
  int smooth_rounds = 3;
  // A piece vertex takes the mean of this many nearest body vertices, and no move at all from
  // this far off the body.
  std::size_t nearest = 8;
  float fade = 0.25f;
  // What lies on the body goes with its surface up to this far off it, and with its own joints from
  // the second distance on.
  float lying = 0.04f;
  float hanging = 0.12f;
  // How far off her what lay on him comes to lie at least: `least` for cloth that lay `sunk` inside
  // his skin, growing evenly to `clearance` for cloth that lay as far off him. Cloth lies inside
  // the skin where the game hides the body under it, which it does only on those the piece is made
  // for.
  float clearance = 0.01f;
  float least = 0.006f;
  float sunk = 0.03f;
};

class BodyField {
 public:
  // The field from the male body (positions, normals and bone map of the game's male body skin)
  // to her body (positions in her bind space, and normals to keep clothes out of it) on her
  // skeleton. False when the male body has no normals or no vertex of it found her body.
  bool build(const SkinFile& male_body, const std::vector<Joint>& her_joints,
             const std::vector<float>& her_body, const std::vector<float>& her_normals = {},
             const FieldSettings& settings = {});

  // The move at a point of her space (zero far from the body).
  std::array<float, 3> move_at(const std::array<float, 3>& point) const;

  // How the body's surface nearest to a point of his space goes with her joints, and how far off
  // the point is. Even: it is a mean over a patch that widens with the distance.
  std::array<float, 3> surface_move_at(const std::array<float, 3>& point, float& distance) const;

  // How far a point lies out of his skin or hers (inside is negative), with the skin's normal
  // there; false far from it.
  bool off_him(const std::array<float, 3>& point, float& off, std::array<float, 3>& normal) const;
  bool off_her(const std::array<float, 3>& point, float& off, std::array<float, 3>& normal) const;

  const FieldSettings& settings() const {
    return settings_;
  }

  std::size_t size() const {
    return points_.size();
  }

 private:
  struct Cell {
    int x = 0;
    int y = 0;
    int z = 0;
    bool operator==(const Cell& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };
  struct CellHash {
    std::size_t operator()(const Cell& cell) const;
  };

  // A body's vertices and normals, looked up by place.
  struct Skin {
    std::vector<std::array<float, 3>> points;
    std::vector<std::array<float, 3>> normals;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;

    void take(const std::vector<float>& positions, const std::vector<float>& directions);
    bool off(const std::array<float, 3>& point, float& distance,
             std::array<float, 3>& normal) const;
  };

  Cell cell_of(const std::array<float, 3>& point) const;

  FieldSettings settings_;
  float cell_size_ = 0.05f;
  std::vector<std::array<float, 3>> points_;
  std::vector<std::array<float, 3>> moves_;
  std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid_;
  Skin his_;
  Skin hers_;
  // The way each of his vertices goes with her joints, and the same thinned out.
  std::vector<std::array<float, 3>> carried_;
  std::vector<std::array<float, 3>> patch_points_;
  std::vector<std::array<float, 3>> patch_moves_;
};

// The piece's positions on her body at rest: `piece` read from its .skin, `carried` from carry()
// for its joints. `lies_on_body`: a hood or a collar, which goes with the surface it lies on. Empty
// when the piece has no mesh.
std::vector<float> fit(const SkinFile& piece, const Carried& carried, const BodyField& field,
                       bool lies_on_body = false);

}  // namespace kcds::runtime::appearance::refit
