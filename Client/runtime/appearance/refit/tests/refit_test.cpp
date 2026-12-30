#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "../body_fit.hpp"
#include "../piece_fit.hpp"
#include "../skin_file.hpp"
#include "kcd2s/testkit.hpp"

using namespace kcds::runtime::appearance::refit;

namespace {

constexpr Matrix34 kIdentity = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

void put_u16(std::vector<std::uint8_t>& bytes, std::size_t at, std::uint16_t value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

void put_u32(std::vector<std::uint8_t>& bytes, std::size_t at, std::uint32_t value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

void put_f32(std::vector<std::uint8_t>& bytes, std::size_t at, float value) {
  std::memcpy(&bytes[at], &value, sizeof(value));
}

// A chunk file with two joints ("Root" and "Head" under it, Head 1.5 m up), and a mesh of two
// vertices: one on Root, one shared half and half.
std::vector<std::uint8_t> small_skin() {
  const std::size_t bones_at = 16 + 3 * 16;
  const std::size_t bones_size = 32 + 2 * 584;
  const std::size_t positions_at = bones_at + bones_size;
  const std::size_t positions_size = 24 + 2 * 12;
  const std::size_t map_at = positions_at + positions_size;
  const std::size_t map_size = 24 + 2 * 12;
  std::vector<std::uint8_t> bytes(map_at + map_size, 0);
  std::memcpy(bytes.data(), "CrCh", 4);
  put_u32(bytes, 4, 0x746);
  put_u32(bytes, 8, 3);
  put_u32(bytes, 12, 16);
  const std::size_t entries[3][3] = {{0x2000, bones_size, bones_at},
                                     {0x1016, positions_size, positions_at},
                                     {0x1016, map_size, map_at}};
  for (std::size_t index = 0; index < 3; ++index) {
    put_u16(bytes, 16 + index * 16, std::uint16_t(entries[index][0]));
    put_u32(bytes, 16 + index * 16 + 8, std::uint32_t(entries[index][1]));
    put_u32(bytes, 16 + index * 16 + 12, std::uint32_t(entries[index][2]));
  }
  const char* names[2] = {"Root", "Head"};
  for (std::size_t joint = 0; joint < 2; ++joint) {
    const std::size_t record = bones_at + 32 + joint * 584;
    for (std::size_t k = 0; k < 12; ++k) {
      put_f32(bytes, record + 264 + k * 4, kIdentity[k]);
    }
    if (joint == 1) {
      put_f32(bytes, record + 264 + 11 * 4, 1.5f);
      put_u32(bytes, record + 572, std::uint32_t(-1));
    }
    std::memcpy(&bytes[record + 312], names[joint], std::strlen(names[joint]));
  }
  put_u32(bytes, positions_at + 4, 0);
  put_u32(bytes, positions_at + 8, 2);
  put_u32(bytes, positions_at + 12, 12);
  const float positions[6] = {0.1f, 0.2f, 0.3f, 0.0f, 0.0f, 1.6f};
  std::memcpy(&bytes[positions_at + 24], positions, sizeof(positions));
  put_u32(bytes, map_at + 4, 9);
  put_u32(bytes, map_at + 8, 2);
  put_u32(bytes, map_at + 12, 12);
  bytes[map_at + 24 + 8] = 255;
  put_u16(bytes, map_at + 36, 0);
  put_u16(bytes, map_at + 38, 1);
  bytes[map_at + 36 + 8] = 128;
  bytes[map_at + 36 + 9] = 127;
  return bytes;
}

// A sphere of points (and its outward normals) around `centre`, all on one joint.
SkinFile sphere(float radius, int rings, int segments) {
  SkinFile skin;
  Joint root;
  root.name = "Root";
  root.bind = kIdentity;
  skin.joints.push_back(root);
  const float pi = 3.14159265f;
  for (int ring = 1; ring < rings; ++ring) {
    const float polar = pi * float(ring) / float(rings);
    for (int segment = 0; segment < segments; ++segment) {
      const float around = 2.0f * pi * float(segment) / float(segments);
      const float n[3] = {std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around),
                          std::cos(polar)};
      for (int k = 0; k < 3; ++k) {
        skin.positions.push_back(n[k] * radius);
        skin.normals.push_back(n[k]);
      }
      Influence influence;
      influence.weights = {1.0f, 0.0f, 0.0f, 0.0f};
      skin.influences.push_back(influence);
    }
  }
  return skin;
}

float mean_radius(const std::vector<float>& positions) {
  float sum = 0.0f;
  const std::size_t count = positions.size() / 3;
  for (std::size_t vertex = 0; vertex < count; ++vertex) {
    const float* p = &positions[vertex * 3];
    sum += std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
  }
  return sum / float(count);
}

}  // namespace

KCD2S_TEST(refit, reads_joints_positions_and_bone_map) {
  SkinFile skin;
  KCD2S_CHECK(read_skin(small_skin(), skin));
  KCD2S_CHECK(skin.joints.size() == 2);
  KCD2S_CHECK(skin.joints[0].name == "Root" && skin.joints[0].parent == -1);
  KCD2S_CHECK(skin.joints[1].name == "Head" && skin.joints[1].parent == 0);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[11] - 1.5f) < 1e-6f);
  KCD2S_CHECK(skin.positions.size() == 6 && std::fabs(skin.positions[5] - 1.6f) < 1e-6f);
  KCD2S_CHECK(skin.influences.size() == 2);
  KCD2S_CHECK(skin.influences[1].joints[1] == 1);
  KCD2S_CHECK(std::fabs(skin.influences[1].weights[0] - 128.0f / 255.0f) < 1e-6f);
}

KCD2S_TEST(refit, a_copy_changes_only_its_positions) {
  const std::vector<std::uint8_t> bytes = small_skin();
  SkinFile skin;
  KCD2S_CHECK(read_skin(bytes, skin));
  std::vector<float> moved = skin.positions;
  moved[0] = 9.0f;
  const std::vector<std::uint8_t> copy = with_positions(bytes, skin, moved);
  KCD2S_CHECK(copy.size() == bytes.size());
  SkinFile again;
  KCD2S_CHECK(read_skin(copy, again));
  KCD2S_CHECK(again.positions == moved);
  std::size_t differing = 0;
  for (std::size_t at = 0; at < bytes.size(); ++at) {
    differing += bytes[at] != copy[at] ? 1 : 0;
  }
  KCD2S_CHECK(differing <= 4);
  // A position list of another size gives nothing.
  KCD2S_CHECK(with_positions(bytes, skin, std::vector<float>(3, 0.0f)).empty());
}

// small_skin with the engine's own vertices (in the other order) and a cloth's data: a word that is
// no link, then the link between its two vertices.
std::vector<std::uint8_t> small_cloth() {
  const std::vector<std::uint8_t> skin = small_skin();
  const std::size_t added = 3 * 16;
  std::vector<std::uint8_t> bytes(skin.begin(), skin.begin() + 16 + 3 * 16);
  bytes.resize(bytes.size() + added, 0);
  bytes.insert(bytes.end(), skin.begin() + 16 + 3 * 16, skin.end());
  put_u32(bytes, 8, 6);
  for (std::size_t index = 0; index < 3; ++index) {
    std::uint32_t offset = 0;
    std::memcpy(&offset, &bytes[16 + index * 16 + 12], sizeof(offset));
    put_u32(bytes, 16 + index * 16 + 12, offset + std::uint32_t(added));
  }
  const std::size_t sizes[3] = {32 + 2 * 64, 2 * 2, 12 + 12};
  const std::uint16_t types[3] = {0x2005, 0x2006, 0x101A};
  for (std::size_t index = 0; index < 3; ++index) {
    const std::size_t entry = 16 + (3 + index) * 16;
    put_u16(bytes, entry, types[index]);
    put_u32(bytes, entry + 8, std::uint32_t(sizes[index]));
    put_u32(bytes, entry + 12, std::uint32_t(bytes.size()));
    bytes.resize(bytes.size() + sizes[index], 0);
  }
  const std::size_t map = bytes.size() - 24 - 4;
  put_u16(bytes, map, 1);
  put_u16(bytes, map + 2, 0);
  const std::size_t link = bytes.size() - 12;
  put_u32(bytes, link - 12, 0);
  put_u32(bytes, link - 8, 1);
  put_f32(bytes, link - 4, 77.0f);
  put_u32(bytes, link, 0);
  put_u32(bytes, link + 4, 1);
  put_f32(bytes, link + 8, 0.01f + 0.04f + 1.69f);
  return bytes;
}

KCD2S_TEST(refit, a_cloth_keeps_its_links_and_inner_vertices_in_step) {
  const std::vector<std::uint8_t> bytes = small_cloth();
  SkinFile skin;
  KCD2S_CHECK(read_skin(bytes, skin));
  const std::vector<float> moved = {0.0f, 0.0f, 0.0f, 0.0f, 3.0f, 4.0f};
  const std::vector<std::uint8_t> copy = with_positions(bytes, skin, moved);
  KCD2S_CHECK(copy.size() == bytes.size());
  float link = 0.0f;
  std::memcpy(&link, &copy[copy.size() - 4], sizeof(link));
  KCD2S_CHECK(std::fabs(link - 25.0f) < 1e-4f);
  // What is no link of these vertices stays.
  float other = 0.0f;
  std::memcpy(&other, &copy[copy.size() - 16], sizeof(other));
  KCD2S_CHECK(other == 77.0f);
  const std::size_t inner = copy.size() - 24 - 4 - 2 * 64;
  float height = 0.0f;
  std::memcpy(&height, &copy[inner + 12 + 8], sizeof(height));
  KCD2S_CHECK(height == 4.0f);
  std::memcpy(&height, &copy[inner + 64 + 12 + 8], sizeof(height));
  KCD2S_CHECK(height == 0.0f);
}

KCD2S_TEST(refit, not_a_chunk_file_is_refused) {
  SkinFile skin;
  KCD2S_CHECK(!read_skin(std::vector<std::uint8_t>(64, 0), skin));
  std::vector<std::uint8_t> bytes = small_skin();
  put_u32(bytes, 4, 0x745);
  KCD2S_CHECK(!read_skin(bytes, skin));
}

KCD2S_TEST(refit, carry_follows_her_joints_and_the_nearest_ancestor) {
  std::vector<Joint> piece(3);
  piece[0].name = "Root";
  piece[0].bind = kIdentity;
  piece[1].name = "Head";
  piece[1].parent = 0;
  piece[1].bind = kIdentity;
  piece[1].bind[11] = 1.6f;
  piece[2].name = "strap";
  piece[2].parent = 1;
  piece[2].bind = kIdentity;
  std::vector<Joint> hers(2);
  hers[0].name = "Root";
  hers[0].bind = kIdentity;
  hers[1].name = "Head";
  hers[1].parent = 0;
  hers[1].bind = kIdentity;
  hers[1].bind[11] = 1.5f;
  const Carried carry_result = carry(piece, hers);
  const std::vector<Matrix34>& carried = carry_result.moves;
  KCD2S_CHECK(std::fabs(carried[0][11]) < 1e-6f);
  // Her head is 10 cm lower: what hangs on the head comes down with it, the strap too.
  KCD2S_CHECK(std::fabs(carried[1][11] + 0.1f) < 1e-5f);
  KCD2S_CHECK(std::fabs(carried[2][11] + 0.1f) < 1e-5f);
}

KCD2S_TEST(refit, a_piece_follows_the_smaller_body) {
  // His body a sphere of 20 cm, hers of 15 cm, the piece 3 cm off his.
  const SkinFile his = sphere(0.20f, 24, 48);
  const SkinFile hers_body = sphere(0.15f, 24, 48);
  const SkinFile piece = sphere(0.23f, 12, 24);
  std::vector<Joint> her_joints = his.joints;
  BodyField field;
  FieldSettings settings;
  settings.reach = 0.10f;
  KCD2S_CHECK(field.build(his, her_joints, hers_body.positions, {}, settings));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, her_joints), field);
  KCD2S_CHECK(fitted.size() == piece.positions.size());
  // It keeps its 3 cm off her body, give or take the mesh's own spacing.
  KCD2S_CHECK(std::fabs(mean_radius(fitted) - 0.18f) < 0.01f);
}

KCD2S_TEST(refit, a_piece_is_written_where_her_joints_rest) {
  // Her only joint rests 10 cm lower than his; her body has his shape around it.
  const SkinFile his = sphere(0.20f, 24, 48);
  const SkinFile piece = sphere(0.23f, 12, 24);
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[11] = -0.1f;
  std::vector<float> her_body = his.positions;
  for (std::size_t at = 2; at < her_body.size(); at += 3) {
    her_body[at] -= 0.1f;
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, her_joints), field);
  KCD2S_CHECK(fitted.size() == piece.positions.size());
  // The whole piece comes down with the joint, and keeps its shape.
  for (std::size_t at = 0; at < fitted.size(); at += 3) {
    KCD2S_CHECK(std::fabs(fitted[at] - piece.positions[at]) < 0.005f);
    KCD2S_CHECK(std::fabs(fitted[at + 1] - piece.positions[at + 1]) < 0.005f);
    KCD2S_CHECK(std::fabs(fitted[at + 2] - (piece.positions[at + 2] - 0.1f)) < 0.005f);
  }
}

KCD2S_TEST(refit, far_from_the_body_nothing_moves) {
  const SkinFile his = sphere(0.20f, 16, 32);
  const SkinFile hers_body = sphere(0.15f, 16, 32);
  const SkinFile piece = sphere(0.60f, 6, 12);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, hers_body.positions));
  const std::vector<float> fitted = fit(piece, carry(piece.joints, his.joints), field);
  KCD2S_CHECK(fitted == piece.positions);
}

namespace {

// A body 20 cm thick along the height axis from 0 to 1 m on two joints: "Hips" below the middle
// and "Spine" above it, blended over 20 cm.
SkinFile column(float radius) {
  SkinFile skin;
  for (const char* name : {"Hips", "Spine"}) {
    Joint joint;
    joint.name = name;
    joint.bind = kIdentity;
    skin.joints.push_back(joint);
  }
  for (int row = 0; row <= 50; ++row) {
    const float height = float(row) / 50.0f;
    const float upper = std::min(std::max((height - 0.4f) / 0.2f, 0.0f), 1.0f);
    for (int segment = 0; segment < 32; ++segment) {
      const float around = 6.2831853f * float(segment) / 32.0f;
      const float n[3] = {std::cos(around), std::sin(around), 0.0f};
      for (int k = 0; k < 3; ++k) {
        skin.positions.push_back(k == 2 ? height : n[k] * radius);
        skin.normals.push_back(n[k]);
      }
      Influence influence;
      influence.joints = {0, 1, 0, 0};
      influence.weights = {1.0f - upper, upper, 0.0f, 0.0f};
      skin.influences.push_back(influence);
    }
  }
  return skin;
}

}  // namespace

KCD2S_TEST(refit, cloth_on_joints_of_its_own_joins_the_rest_without_a_step) {
  const SkinFile his = column(0.10f);
  // Her hips stand 4 cm further back and her spine 1 cm; her body has his shape.
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[7] = 0.04f;
  her_joints[1].bind[7] = 0.01f;
  std::vector<float> her_body = his.positions;
  for (std::size_t vertex = 0; vertex < her_body.size() / 3; ++vertex) {
    const Influence& influence = his.influences[vertex];
    her_body[vertex * 3 + 1] += 0.04f * influence.weights[0] + 0.01f * influence.weights[1];
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body, his.normals));
  // A coat 2 cm off him: above 0.45 m held by the spine, below it by a joint of the cloth.
  SkinFile coat = column(0.12f);
  Joint cloth;
  cloth.name = "vcloth_joint_0";
  cloth.parent = 0;
  cloth.bind = kIdentity;
  coat.joints.push_back(cloth);
  for (std::size_t vertex = 0; vertex < coat.influences.size(); ++vertex) {
    coat.influences[vertex].joints = {std::uint16_t(coat.positions[vertex * 3 + 2] > 0.45f ? 1 : 2),
                                      0, 0, 0};
    coat.influences[vertex].weights = {1.0f, 0.0f, 0.0f, 0.0f};
  }
  const Carried carried = carry(coat.joints, her_joints);
  KCD2S_CHECK(carried.hers[1] && !carried.hers[2]);
  const std::vector<float> fitted = fit(coat, carried, field);
  KCD2S_CHECK(fitted.size() == coat.positions.size());
  for (std::size_t vertex = 32; vertex < coat.influences.size(); ++vertex) {
    // Each row stands 2 cm above the one below it and moves at most 1 cm against it.
    const float back = fitted[vertex * 3 + 1] - coat.positions[vertex * 3 + 1];
    const std::size_t below = vertex - 32;
    const float back_below = fitted[below * 3 + 1] - coat.positions[below * 3 + 1];
    KCD2S_CHECK(std::fabs(back - back_below) < 0.01f);
  }
  // The hem goes with the hips.
  KCD2S_CHECK(std::fabs(fitted[1] - coat.positions[1] - 0.04f) < 0.005f);
}

KCD2S_TEST(refit, nothing_that_lay_off_him_ends_inside_her) {
  const SkinFile his = column(0.10f);
  // She is 3 cm wider in a band the field, told to look no further than 1 cm, does not see.
  SkinFile hers = column(0.13f);
  BodyField field;
  FieldSettings settings;
  settings.reach = 0.01f;
  std::vector<float> her_body = his.positions;
  for (std::size_t vertex = 0; vertex < her_body.size() / 3; ++vertex) {
    const float height = her_body[vertex * 3 + 2];
    if (height > 0.4f && height < 0.6f) {
      std::copy_n(&hers.positions[vertex * 3], 3, &her_body[vertex * 3]);
    }
  }
  KCD2S_CHECK(field.build(his, his.joints, her_body, his.normals, settings));
  const SkinFile shirt = column(0.105f);
  const std::vector<float> fitted = fit(shirt, carry(shirt.joints, his.joints), field);
  for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
    const float height = shirt.positions[vertex * 3 + 2];
    const float radius = std::hypot(fitted[vertex * 3], fitted[vertex * 3 + 1]);
    if (height > 0.42f && height < 0.58f) {
      KCD2S_CHECK(radius > 0.133f);
    }
    if (height < 0.3f || height > 0.7f) {
      KCD2S_CHECK(std::fabs(radius - 0.105f) < 0.006f);
    }
  }
}

KCD2S_TEST(refit, a_piece_tighter_than_the_hidden_body_comes_out_in_order) {
  const SkinFile hers = column(0.10f);
  const SkinFile his = column(0.12f);
  BodyField field;
  KCD2S_CHECK(field.build(hers, hers.joints, his.positions, his.normals));
  // The body she hides under the dress stands out 2 cm through its lining and 1 cm through the
  // rest.
  float before = 0.12f;
  for (const float radius : {0.08f, 0.09f, 0.105f}) {
    const SkinFile layer = column(radius);
    const std::vector<float> fitted = fit(layer, carry(layer.joints, hers.joints), field);
    float nearest = 1.0f;
    float farthest = 0.0f;
    for (std::size_t vertex = 0; vertex < fitted.size() / 3; ++vertex) {
      const float off = std::hypot(fitted[vertex * 3], fitted[vertex * 3 + 1]);
      nearest = std::min(nearest, off);
      farthest = std::max(farthest, off);
    }
    KCD2S_CHECK(nearest > before);
    before = farthest;
  }
  KCD2S_CHECK(before < 0.14f);
  // What lies deep inside stays there.
  const SkinFile inside = column(0.03f);
  const std::vector<float> fitted = fit(inside, carry(inside.joints, hers.joints), field);
  KCD2S_CHECK(std::hypot(fitted[0], fitted[1]) < 0.06f);
}

KCD2S_TEST(refit, a_hood_lies_as_the_shoulders_lie) {
  const SkinFile his = column(0.10f);
  std::vector<Joint> her_joints = his.joints;
  her_joints[0].bind[11] = -0.08f;
  her_joints[1].bind[11] = -0.12f;
  std::vector<float> her_body = his.positions;
  for (std::size_t vertex = 0; vertex < her_body.size() / 3; ++vertex) {
    her_body[vertex * 3 + 2] -=
        0.08f * his.influences[vertex].weights[0] + 0.12f * his.influences[vertex].weights[1];
  }
  BodyField field;
  KCD2S_CHECK(field.build(his, her_joints, her_body, his.normals));
  // It lies 2 cm off the lower body but hangs on the joint of the upper one.
  SkinFile hood = column(0.12f);
  for (Influence& influence : hood.influences) {
    influence.weights = {0.0f, 1.0f, 0.0f, 0.0f};
  }
  const Carried carried = carry(hood.joints, her_joints);
  const std::vector<float> worn = fit(hood, carried, field, true);
  KCD2S_CHECK(std::fabs(worn[2] - hood.positions[2] + 0.08f) < 0.005f);
  const std::vector<float> hanging = fit(hood, carried, field);
  KCD2S_CHECK(std::fabs(hanging[2] - hood.positions[2] + 0.12f) < 0.005f);
}

KCD2S_TEST(refit, the_joints_of_a_cloth_go_with_its_simulated_vertices) {
  // small_skin's second joint is one she lacks and lies on the simulated mesh's second vertex.
  std::vector<std::uint8_t> bytes = small_skin();
  const std::size_t bones = 16 + 3 * 16 + 32;
  const std::size_t second = bones + 584;
  bytes[second + 312] = 'V';
  put_f32(bytes, second + 264 + 11 * 4, 1.6f);
  // Its inverse: turned a quarter about the height axis, so the shift is turned as well.
  const Matrix34 bind = {0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1.6f};
  const Matrix34 inverse = {0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, -1.6f};
  std::memcpy(&bytes[second + 264], bind.data(), sizeof(bind));
  std::memcpy(&bytes[second + 216], inverse.data(), sizeof(inverse));
  const SkinFile his = sphere(0.20f, 24, 48);
  BodyField field;
  KCD2S_CHECK(field.build(his, his.joints, his.positions, his.normals));
  SimulatedMesh simulated;
  simulated.before = {{0.0f, 0.0f, 1.6f}, {0.0f, 0.02f, 1.6f}};
  simulated.after = {{0.03f, 0.01f, 1.5f}, {0.0f, 0.0f, 0.0f}};
  const std::vector<std::uint8_t> fitted =
      fit_piece(bytes, his.joints, field, FitOptions{}, simulated);
  SkinFile skin;
  KCD2S_CHECK(read_skin(fitted, skin));
  KCD2S_CHECK(skin.joints[0].bind == kIdentity);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[3] - 0.03f) < 1e-5f);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[7] - 0.01f) < 1e-5f);
  KCD2S_CHECK(std::fabs(skin.joints[1].bind[11] - 1.5f) < 1e-5f);
  Matrix34 back{};
  std::memcpy(back.data(), &fitted[second + 216], sizeof(back));
  KCD2S_CHECK(std::fabs(back[3] + 0.01f) < 1e-5f);
  KCD2S_CHECK(std::fabs(back[7] - 0.03f) < 1e-5f);
  KCD2S_CHECK(std::fabs(back[11] + 1.5f) < 1e-5f);

  // The simulated file itself: each joint goes with its own vertex.
  SimulatedMesh own;
  FitOptions options;
  options.is_simulated = true;
  KCD2S_CHECK(!fit_piece(bytes, his.joints, field, options, own).empty());
  KCD2S_CHECK(own.before.size() == 2 && own.after.size() == 2);
}
