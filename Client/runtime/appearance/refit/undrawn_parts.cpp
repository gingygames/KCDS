#include "undrawn_parts.hpp"

#include <algorithm>
#include <array>
#ifdef _WIN32
#include <intrin.h>
#else
#include <atomic>
#endif
#include <cstring>
#include <string_view>
#include <vector>

#include "worn_pieces.hpp"

namespace kcds::runtime::appearance::refit::undrawn {
namespace {

constexpr std::size_t kGender = 24;
constexpr std::size_t kGenderSet = 25;
constexpr std::size_t kFeatures = 0x68;
constexpr std::size_t kFeatureSize = 0x48;
constexpr std::size_t kFeatureName = 0x08;
constexpr std::size_t kFeatureMaterial = 0x10;
constexpr std::size_t kMostFeatures = 512;
// A part his body leaves undrawn: its material is the one that draws nothing.
constexpr std::string_view kUndrawnPart = "MailSkirt";
// The stand-ins for a whole body seen from afar: hers has its own.
constexpr std::string_view kFarBody = "Uberlod";
// std::_Ref_count_base as the game's compiler lays it out: its vtable (_Destroy, then
// _Delete_this), the uses and the weak uses.
constexpr std::size_t kUses = 8;
constexpr std::size_t kWeakUses = 12;
constexpr std::size_t kDestroySlot = 0;
constexpr std::size_t kDeleteSlot = 1;
// The women's bodies held until his is read; one more than this goes without his parts.
constexpr std::size_t kMostWaiting = 64;

using Feature = std::array<std::uint8_t, kFeatureSize>;
using CountCall = void (*)(void* count);

// A std::vector as the game's compiler lays it out.
struct Features {
  const std::uint8_t* begin = nullptr;
  const std::uint8_t* end = nullptr;
  const std::uint8_t* room = nullptr;
};

// A woman's body and the reference to it held while it waits for his.
struct Held {
  std::uint8_t* body = nullptr;
  void* count = nullptr;
};

const void* body_vtable = nullptr;
MergeFeatures merge_features = nullptr;
Logger log_line = nullptr;
// His undrawn parts, as they lie in his body, which is held from then on: they are only read from
// here, and their names and materials stay his body's.
std::vector<Feature> undrawn_parts;
// The women's bodies that were there before his was read.
std::vector<Held> waiting;

template <class T>
T read(const void* object, std::size_t offset) {
  T value{};
  std::memcpy(&value, static_cast<const std::uint8_t*>(object) + offset, sizeof(value));
  return value;
}

#ifdef _WIN32
static_assert(sizeof(long) == sizeof(std::int32_t));

volatile long* counter_ptr(void* count, std::size_t offset) {
  return reinterpret_cast<volatile long*>(static_cast<std::uint8_t*>(count) + offset);
}

long load_counter(void* count, std::size_t offset) {
  return _InterlockedCompareExchange(counter_ptr(count, offset), 0, 0);
}

long increment_counter(void* count, std::size_t offset) {
  return _InterlockedIncrement(counter_ptr(count, offset));
}

long decrement_counter(void* count, std::size_t offset) {
  return _InterlockedDecrement(counter_ptr(count, offset));
}
#else
std::atomic_ref<std::int32_t> counter(void* count, std::size_t offset) {
  return std::atomic_ref<std::int32_t>(
      *reinterpret_cast<std::int32_t*>(static_cast<std::uint8_t*>(count) + offset));
}

std::int32_t load_counter(void* count, std::size_t offset) {
  return counter(count, offset).load();
}

std::int32_t increment_counter(void* count, std::size_t offset) {
  return counter(count, offset).fetch_add(1) + 1;
}

std::int32_t decrement_counter(void* count, std::size_t offset) {
  return counter(count, offset).fetch_sub(1) - 1;
}
#endif

void call(void* count, std::size_t slot) {
  const auto* vtable = read<const CountCall*>(count, 0);
  vtable[slot](count);
}

void hold(void* count) {
  increment_counter(count, kUses);
}

// Lets go of a reference as a shared_ptr does: the last use destroys the object, the last weak use
// the count itself.
void release(void* count) {
  if (decrement_counter(count, kUses) != 0) {
    return;
  }
  call(count, kDestroySlot);
  if (decrement_counter(count, kWeakUses) == 0) {
    call(count, kDeleteSlot);
  }
}

std::string_view name_of(const std::uint8_t* feature) {
  const char* name = read<const char*>(feature, kFeatureName);
  return name ? name : "";
}

// The features of a body, or none when they cannot be what the game keeps there.
Features features_of(const std::uint8_t* body) {
  const auto features = read<Features>(body, kFeatures);
  if (!features.begin || features.end < features.begin) {
    return {};
  }
  const std::size_t count = std::size_t(features.end - features.begin) / kFeatureSize;
  if (count > kMostFeatures) {
    return {};
  }
  return {features.begin, features.begin + count * kFeatureSize, features.end};
}

// Whether a woman's body names the part his leaves undrawn: she has his parts already.
bool has_his(const std::uint8_t* body) {
  const Features features = features_of(body);
  for (const std::uint8_t* at = features.begin; at < features.end; at += kFeatureSize) {
    if (name_of(at) == kUndrawnPart) {
      return true;
    }
  }
  return false;
}

void read_his(const std::uint8_t* body) {
  const Features features = features_of(body);
  const void* nothing = nullptr;
  for (const std::uint8_t* at = features.begin; at < features.end; at += kFeatureSize) {
    if (name_of(at) == kUndrawnPart) {
      nothing = read<const void*>(at, kFeatureMaterial);
    }
  }
  if (!nothing) {
    return;
  }
  for (const std::uint8_t* at = features.begin; at < features.end; at += kFeatureSize) {
    if (read<const void*>(at, kFeatureMaterial) == nothing &&
        name_of(at).substr(0, kFarBody.size()) != kFarBody) {
      std::memcpy(undrawn_parts.emplace_back().data(), at, kFeatureSize);
    }
  }
  if (log_line) {
    log_line("REFIT %zu parts of men's clothes are not drawn on a woman", undrawn_parts.size());
  }
}

void give(std::uint8_t* body) {
  const std::uint8_t* begin = undrawn_parts.front().data();
  const std::uint8_t* end = begin + undrawn_parts.size() * kFeatureSize;
  const Features his{begin, end, end};
  merge_features(body + kFeatures, &his);
}

// Holds a woman's body put on before his until his parts can be given to her.
void wait_for_his(std::uint8_t* body, void* count) {
  if (!count || waiting.size() >= kMostWaiting) {
    return;
  }
  const bool held = std::any_of(waiting.begin(), waiting.end(),
                                [body](const Held& one) { return one.body == body; });
  if (held) {
    return;
  }
  hold(count);
  waiting.push_back({body, count});
}

// Gives his parts to the women's bodies that waited for them. One nothing else holds any more is
// only let go of.
void give_waiting() {
  std::vector<Held> held;
  held.swap(waiting);
  for (const Held& one : held) {
    if (load_counter(one.count, kUses) > 1 && !has_his(one.body)) {
      give(one.body);
    }
    release(one.count);
  }
}

}  // namespace

bool install(const void* given_vtable, MergeFeatures merge, Logger logger) {
  body_vtable = given_vtable;
  merge_features = merge;
  log_line = logger;
  return body_vtable && merge_features;
}

void component_added(void* const* component) {
  if (!body_vtable || !merge_features || !component || !component[0] ||
      read<const void*>(component[0], 0) != body_vtable) {
    return;
  }
  auto* body = static_cast<std::uint8_t*>(component[0]);
  void* count = component[1];
  if (!body[kGenderSet]) {
    return;
  }
  if (body[kGender] == pieces::kMale) {
    // His parts are taken only from a body that can be held for as long as they are given.
    if (!undrawn_parts.empty() || !count) {
      return;
    }
    read_his(body);
    if (!undrawn_parts.empty()) {
      hold(count);
      give_waiting();
    }
    return;
  }
  if (body[kGender] != pieces::kFemale || has_his(body)) {
    return;
  }
  if (undrawn_parts.empty()) {
    wait_for_his(body, count);
  } else {
    give(body);
  }
}

}  // namespace kcds::runtime::appearance::refit::undrawn
