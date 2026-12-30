// Clothing and armour made for one gender fitted to a body of the other when it is worn there
// (body_fit.hpp is the math), WHGame 1.5.5.
//
// A piece is a clothing component (C_Clothing, clothing@entitymodule@wh): its file path (a
// CryString at + 32, under Objects/characters/), its gender (+ 24, set when + 25: 1 male) and its
// elements (a vector of shared_ptr at + 80). A skin element (C_SkinElement, 56 bytes) holds its
// equipment part (+ 8: 1 head, 2 torso, 3 arms, 4 hands, 5 legs, 6 feet, 10 neck, 11 waist, 12
// belt), its model and material (each an optional CryString: the string at + 24 / + 40, set when
// + 32 / + 48 is). A cloth element (C_VClothElement, 216 bytes: a coat's skirts) starts the same
// and names the mesh it is simulated with (+ 56, set when + 64), another skin beside the first. The
// game draws the file "Objects/characters/" + file path + model.
//
// On a body of the other gender a piece is put on as a copy of its own (the component's clone,
// vtable slot 1) whose body-part skins and cloths are copies of the originals' elements with a
// model of their own beside the original file: kcds_female_<name>.skin on a woman and
// kcds_male_<name>.skin on a man, the original moved onto that body. Those files are written once
// as small packs in %TEMP%\kcds-characters\refit (kept for the next start) and mounted as the
// female skeleton's pack is. A copy of a woman's skirt for a man also hides the waist of the hose
// under it, as his own tunics do: the groups of body and clothing vertices a component hides are a
// std::set of shared_ptr at + 40, each group with its name at + 8. The copies are kept for the rest
// of the game; the gender the piece was made for still wears the piece itself. Head pieces, and any
// piece whose skin cannot be read or fitted, stay as they are.
//
// Engine thread only.
#pragma once

#include <cstddef>
#include <cstdint>

namespace kcds::runtime::appearance::refit::pieces {

using Logger = void (*)(const char* format, ...);

struct Natives {
  const std::uint8_t* image = nullptr;  // WHGame.dll as loaded, for the classes' vtables (RTTI)
  std::size_t image_size = 0;
  void* (*allocate)(std::size_t size) = nullptr;  // the game's allocator
  void (*string_init)(void* string) = nullptr;    // an empty CryString in place
  void* (*string_assign)(void* string, const char* text) = nullptr;
  // Fills a component's set of hiding groups with those named in a text ({ characters, length }, a
  // space between names), emptied first. Missing: hose shows through a skirt.
  void (*name_hiding_groups)(void* groups, void* text) = nullptr;
};

// The genders as a component and the clothing manager's owner say them.
inline constexpr std::uint8_t kMale = 1;
inline constexpr std::uint8_t kFemale = 2;

// False when a class's vtable or a native is missing: every piece is then worn as made.
bool install(const Natives& natives, Logger logger);

// The game's CryPak and the binding root the mod packs are opened with, once it has them.
void set_pak(void* pak, const char* binding_root);

// For the clothing add of a body of gender `wearer`: the shared_ptr (two pointers) of the fitted
// copy of the component `component` points to, or null to add it as it is.
void* const* fitted_for(std::uint8_t wearer, void* const* component);

}  // namespace kcds::runtime::appearance::refit::pieces
