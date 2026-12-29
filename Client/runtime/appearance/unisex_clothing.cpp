#include "unisex_clothing.hpp"

#include <intrin.h>

#include "MinHook.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "refit/worn_pieces.hpp"

namespace kcds::runtime::appearance::unisex_clothing {
namespace {

using refit::pieces::kFemale;
using refit::pieces::kMale;

using WearCheck = bool(__fastcall*)(void* klass, void* soul);
using AddComponent = char(__fastcall*)(void* manager, void** component, void* layer);
using GenderCall = std::uint8_t(__fastcall*)(void* object);

constexpr std::size_t kClassClothing = 208;
constexpr std::size_t kClothingGender = 24;
constexpr std::size_t kClothingGenderValid = 25;

// The clothing manager's owner (manager + 8) and the gender call of it and of a soul.
constexpr std::size_t kManagerOwner = 8;
constexpr std::size_t kOwnerGenderSlot = 7;
constexpr std::size_t kSoulGenderSlot = 41;

WearCheck original_wear_check = nullptr;
AddComponent original_add_component = nullptr;

template <class T>
T read(const void* object, std::size_t offset) {
  T value;
  std::memcpy(&value, static_cast<const std::uint8_t*>(object) + offset, sizeof(value));
  return value;
}

std::uint8_t gender_of(void* object, std::size_t slot) {
  void* const* vtable = read<void* const*>(object, 0);
  return reinterpret_cast<GenderCall>(vtable[slot])(object);
}

bool is_gender(std::uint8_t gender) {
  return gender == kMale || gender == kFemale;
}

// Makes a component say its wearer's gender until this is dropped.
class WearersForTheCall {
 public:
  WearersForTheCall(std::uint8_t* component, std::uint8_t wearer) {
    if (component && is_gender(wearer) && component[kClothingGenderValid] &&
        is_gender(component[kClothingGender]) && component[kClothingGender] != wearer) {
      own_ = component[kClothingGender];
      component[kClothingGender] = wearer;
      changed_ = component;
    }
  }

  ~WearersForTheCall() {
    if (changed_) {
      changed_[kClothingGender] = own_;
    }
  }

  WearersForTheCall(const WearersForTheCall&) = delete;
  WearersForTheCall& operator=(const WearersForTheCall&) = delete;

 private:
  std::uint8_t* changed_ = nullptr;
  std::uint8_t own_ = 0;
};

bool __fastcall any_gender_wear_check(void* klass, void* soul) {
  auto* component = klass ? read<std::uint8_t*>(klass, kClassClothing) : nullptr;
  const std::uint8_t wearer = soul ? gender_of(soul, kSoulGenderSlot) : std::uint8_t{0};
  WearersForTheCall same(component, wearer);
  return original_wear_check(klass, soul);
}

char __fastcall any_gender_add_component(void* manager, void** component, void* layer) {
  void* owner = manager ? read<void*>(manager, kManagerOwner) : nullptr;
  const std::uint8_t wearer = owner ? gender_of(owner, kOwnerGenderSlot) : std::uint8_t{0};
  // A piece of the other gender: its copy fitted to this body (refit/worn_pieces.hpp), passed as a
  // shared_ptr of its own with a reference added, as the add may release what it is given.
  void* fitted[2] = {nullptr, nullptr};
  if (is_gender(wearer)) {
    if (void* const* copy = refit::pieces::fitted_for(wearer, component)) {
      fitted[0] = copy[0];
      fitted[1] = copy[1];
      if (fitted[1]) {
        _InterlockedIncrement(
            reinterpret_cast<volatile long*>(static_cast<std::uint8_t*>(fitted[1]) + 8));
      }
      component = fitted;
    }
  }
  WearersForTheCall same(component ? static_cast<std::uint8_t*>(*component) : nullptr, wearer);
  return original_add_component(manager, component, layer);
}

bool hook(void* target, void* detour, void** original) {
  return target && MH_CreateHook(target, detour, original) == MH_OK &&
         MH_EnableHook(target) == MH_OK;
}

}  // namespace

bool install(void* wear_check, void* add_component) {
  const bool wear = hook(wear_check, reinterpret_cast<void*>(any_gender_wear_check),
                         reinterpret_cast<void**>(&original_wear_check));
  const bool add = hook(add_component, reinterpret_cast<void*>(any_gender_add_component),
                        reinterpret_cast<void**>(&original_add_component));
  return wear && add;
}

}  // namespace kcds::runtime::appearance::unisex_clothing
