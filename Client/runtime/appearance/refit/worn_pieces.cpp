#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "worn_pieces.hpp"

#include <windows.h>

#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "../../files/stored_zip.hpp"
#include "body_fit.hpp"
#include "kcd2s/bridge/sigscan.hpp"
#include "piece_fit.hpp"
#include "skin_file.hpp"

namespace kcds::runtime::appearance::refit::pieces {
namespace {

constexpr char kClothingType[] = ".?AVC_Clothing@clothing@entitymodule@wh@@";
constexpr char kSkinElementType[] = ".?AVC_SkinElement@clothing@entitymodule@wh@@";
constexpr char kClothElementType[] = ".?AVC_VClothElement@clothing@entitymodule@wh@@";
constexpr char kClothCountType[] =
    ".?AV?$_Ref_count@VC_VClothElement@clothing@entitymodule@wh@@@std@@";
constexpr char kSkinCountType[] =
    ".?AV?$_Ref_count@VC_SkinElement@clothing@entitymodule@wh@@@std@@";

// C_Component / C_Clothing.
constexpr std::size_t kGender = 24;
constexpr std::size_t kGenderSet = 25;
constexpr std::size_t kFilePath = 32;
constexpr std::size_t kHidingGroups = 40;
constexpr std::size_t kElementsBegin = 80;
constexpr std::size_t kElementsEnd = 88;
constexpr std::size_t kCloneSlot = 1;
// std::set as the game's compiler lays it out: the head node, whose parent is the root; a node's
// links, whether it is the head, and its value.
constexpr std::size_t kNodeLeft = 0;
constexpr std::size_t kNodeParent = 8;
constexpr std::size_t kNodeRight = 16;
constexpr std::size_t kNodeIsHead = 25;
constexpr std::size_t kNodeValue = 32;
constexpr std::size_t kGroupName = 8;
// The group a man's tunics and coats hide the waist of his hose with.
constexpr char kHoseWaist[] = "UnderWaistWithoutSplit";
// C_SkinElement.
constexpr std::size_t kSkinElementSize = 56;
constexpr std::size_t kPart = 8;
constexpr std::size_t kModel = 24;
constexpr std::size_t kModelSet = 32;
constexpr std::size_t kMaterial = 40;
constexpr std::size_t kMaterialSet = 48;
// C_VClothElement: the same as far as its material, then its own.
constexpr std::size_t kClothElementSize = 216;
constexpr std::size_t kSimulation = 56;
constexpr std::size_t kSimulationSet = 64;
constexpr std::size_t kBlendJoint = 192;
constexpr std::size_t kBlendJointSet = 200;
// std::_Ref_count of either element: its vtable, uses, weak uses, the element.
constexpr std::size_t kCountSize = 24;

// The parts refitted: torso, arms, hands, legs, feet, neck (hoods and collars), waist, belt
// (equipment_part.xml).
constexpr std::uint32_t kNeck = 10;
constexpr std::uint32_t kWaist = 11;
constexpr std::uint32_t kBodyParts[] = {2, 3, 4, 5, 6, kNeck, kWaist, 12};

constexpr char kCharacters[] = "Objects/characters/";
constexpr char kMaleBody[] = "Objects/characters/humans/male/body/male_body.skin";
constexpr char kFemaleBody[] = "Objects/characters/humans/female/body/female_body_naked.skin";
constexpr char kMaleSkeleton[] = "Objects/characters/humans/male/skeleton/male.chr";
constexpr char kFemaleSkeleton[] = "Objects/characters/humans/female/skeleton/female.chr";
// A new fitting gives the cached files a new name.
constexpr char kFitVersion[] = "4";

// ICryPak by byte offset in its vtable: FOpen, FReadRaw, FGetSize, FClose, OpenPacks.
constexpr std::size_t kPakOpen = 288;
constexpr std::size_t kPakRead = 304;
constexpr std::size_t kPakSize = 368;
constexpr std::size_t kPakClose = 440;
constexpr std::size_t kPakOpenPacks = 0x48;
constexpr unsigned kModPakFlags = 0x10400;
constexpr std::size_t kMaxFileBytes = 64 * 1024 * 1024;

Natives natives;
Logger log_line = nullptr;
const void* clothing_vtable = nullptr;
const void* skin_element_vtable = nullptr;
const void* skin_count_vtable = nullptr;
const void* cloth_element_vtable = nullptr;
const void* cloth_count_vtable = nullptr;
void* pak = nullptr;
std::string binding_root;

struct Fitted {
  void* shared[2] = {nullptr, nullptr};
};

// The clothes of one gender on the other: the bodies and skeleton measured, what the fitted files
// are called, and what came out of it.
struct Direction {
  std::uint8_t made_for;
  const char* made_for_body;
  const char* wearer_body;
  const char* wearer_skeleton;
  const char* prefix;
  const char* wearer_name;
  std::unique_ptr<BodyField> body_field;
  std::vector<Joint> wearer_joints;
  bool body_tried = false;
  // Each piece worn: its fitted copy, or none when it has nothing to fit.
  std::unordered_map<const void*, Fitted> fitted;
};

Direction for_women{
    kMale, kMaleBody, kFemaleBody, kFemaleSkeleton, "kcds_female_", "a woman's body", nullptr,
    {},    false,     {}};
Direction for_men{kFemale,        kFemaleBody, kMaleBody, kMaleSkeleton, "kcds_male_",
                  "a man's body", nullptr,     {},        false,         {}};
// The copies themselves, which are put on as they are.
std::unordered_set<const void*> copies;

template <class T>
T read(const void* object, std::size_t offset) {
  T value{};
  std::memcpy(&value, static_cast<const std::uint8_t*>(object) + offset, sizeof(value));
  return value;
}

template <class Fn>
Fn slot(void* object, std::size_t offset) {
  return reinterpret_cast<Fn>((*reinterpret_cast<void***>(object))[offset / sizeof(void*)]);
}

const char* text_of(const void* object, std::size_t offset) {
  const char* text = read<const char*>(object, offset);
  return text ? text : "";
}

const void* vtable_of(const char* type) {
  const std::size_t at = kcd2s::bridge::rtti_vtable(
      natives.image, natives.image_size, reinterpret_cast<std::uintptr_t>(natives.image), type);
  return at == kcd2s::bridge::knpos ? nullptr : natives.image + at;
}

bool read_game_file(const std::string& path, std::vector<std::uint8_t>& out) {
  using Open = void*(__fastcall*)(void*, const char*, const char*, unsigned);
  using Read = std::size_t(__fastcall*)(void*, void*, std::size_t, std::size_t, void*);
  using Size = std::size_t(__fastcall*)(void*, void*);
  using Close = int(__fastcall*)(void*, void*);
  void* file = slot<Open>(pak, kPakOpen)(pak, path.c_str(), "rb", 0);
  if (!file) {
    return false;
  }
  const std::size_t size = slot<Size>(pak, kPakSize)(pak, file);
  bool done = false;
  if (size > 0 && size <= kMaxFileBytes) {
    out.resize(size);
    done = slot<Read>(pak, kPakRead)(pak, out.data(), 1, size, file) == size;
  }
  slot<Close>(pak, kPakClose)(pak, file);
  return done;
}

// The two bodies' difference, read and measured once.
const BodyField* field(Direction& direction) {
  if (direction.body_tried) {
    return direction.body_field.get();
  }
  direction.body_tried = true;
  std::vector<std::uint8_t> from_bytes;
  std::vector<std::uint8_t> to_bytes;
  std::vector<std::uint8_t> skeleton_bytes;
  SkinFile from;
  SkinFile to;
  SkinFile skeleton;
  if (!read_game_file(direction.made_for_body, from_bytes) ||
      !read_game_file(direction.wearer_body, to_bytes) ||
      !read_game_file(direction.wearer_skeleton, skeleton_bytes) || !read_skin(from_bytes, from) ||
      !read_skin(to_bytes, to) || !read_skin(skeleton_bytes, skeleton)) {
    log_line("REFIT the game's bodies could not be read: pieces go on %s as made",
             direction.wearer_name);
    return nullptr;
  }
  auto built = std::make_unique<BodyField>();
  if (!built->build(from, skeleton.joints, to.positions, to.normals)) {
    log_line("REFIT the bodies' difference could not be measured");
    return nullptr;
  }
  direction.wearer_joints = skeleton.joints;
  direction.body_field = std::move(built);
  log_line("REFIT body field of %zu points ready for %s", direction.body_field->size(),
           direction.wearer_name);
  return direction.body_field.get();
}

std::wstring refit_folder() {
  wchar_t temp[MAX_PATH];
  const DWORD length = GetTempPathW(MAX_PATH, temp);
  if (length == 0 || length >= MAX_PATH) {
    return {};
  }
  std::wstring folder = std::wstring(temp) + L"kcds-characters";
  CreateDirectoryW(folder.c_str(), nullptr);
  folder += L"\\refit";
  CreateDirectoryW(folder.c_str(), nullptr);
  return folder;
}

std::uint64_t fnv1a(const std::string& text) {
  std::uint64_t hash = 1469598103934665603ULL;
  for (const char c : text) {
    hash = (hash ^ std::uint8_t(c)) * 1099511628211ULL;
  }
  return hash;
}

std::string utf8_of(const std::wstring& path) {
  const int size = WideCharToMultiByte(CP_UTF8, 0, path.c_str(), -1, nullptr, 0, nullptr, nullptr);
  if (size <= 1) {
    return {};
  }
  std::string text(std::size_t(size - 1), '\0');
  WideCharToMultiByte(CP_UTF8, 0, path.c_str(), -1, text.data(), size, nullptr, nullptr);
  return text;
}

// The pack kept for a fitted file.
std::wstring pack_of(const std::string& fitted_path) {
  char name[32];
  std::snprintf(name, sizeof(name), "%016llx.pak",
                static_cast<unsigned long long>(fnv1a(fitted_path + "|" + kFitVersion)));
  return refit_folder() + L"\\" + std::wstring(name, name + std::strlen(name));
}

bool kept(const std::string& fitted_path) {
  return GetFileAttributesW(pack_of(fitted_path).c_str()) != INVALID_FILE_ATTRIBUTES;
}

// Writes the fitted file `fitted_path` of the game's skin `original_path` as a pack.
bool write_fitted(Direction& direction, const std::string& original_path,
                  const std::string& fitted_path, const FitOptions& options,
                  SimulatedMesh& simulated) {
  const BodyField* body = field(direction);
  std::vector<std::uint8_t> bytes;
  if (!body || !read_game_file(original_path, bytes)) {
    return false;
  }
  std::vector<std::uint8_t> fitted_bytes =
      fit_piece(bytes, direction.wearer_joints, *body, options, simulated);
  if (fitted_bytes.empty()) {
    return false;
  }
  const std::vector<std::uint8_t> zip =
      files::stored_zip_entries({{fitted_path, std::move(fitted_bytes)}});
  std::ofstream out(pack_of(fitted_path), std::ios::binary | std::ios::trunc);
  out.write(reinterpret_cast<const char*>(zip.data()), std::streamsize(zip.size()));
  return bool(out);
}

bool mount_fitted(const std::string& fitted_path) {
  using OpenPacks = bool(__fastcall*)(void*, const char*, const char*, unsigned, void*);
  const std::string path = utf8_of(pack_of(fitted_path));
  return !path.empty() && slot<OpenPacks>(pak, kPakOpenPacks)(pak, binding_root.c_str(),
                                                              path.c_str(), kModPakFlags, nullptr);
}

bool body_part(std::uint32_t part) {
  for (const std::uint32_t wanted : kBodyParts) {
    if (part == wanted) {
      return true;
    }
  }
  return false;
}

// A text of a copied element made its own: the copy would otherwise free the original's.
void own_text(std::uint8_t* element, std::size_t offset, const std::string& text) {
  natives.string_init(element + offset);
  natives.string_assign(element + offset, text.c_str());
}

// The names an element's fitted files have; empty where it has none of that file.
struct FittedNames {
  std::string model;
  std::string simulation;
};

// A copy of an element (a skin, or a cloth) that draws the fitted files, held by a shared_ptr of
// its own (the two pointers in `shared`). Its strings are its own: nothing of the original is
// released.
bool copy_element(const std::uint8_t* original, bool cloth, const FittedNames& names,
                  void* shared[2]) {
  const std::size_t size = cloth ? kClothElementSize : kSkinElementSize;
  auto* element = static_cast<std::uint8_t*>(natives.allocate(size));
  auto* count = static_cast<std::uint8_t*>(natives.allocate(kCountSize));
  if (!element || !count) {
    return false;
  }
  std::memcpy(element, original, size);
  own_text(element, kModel, names.model);
  if (original[kMaterialSet]) {
    own_text(element, kMaterial, text_of(original, kMaterial));
  }
  if (cloth && original[kSimulationSet]) {
    own_text(element, kSimulation, names.simulation);
  }
  if (cloth && original[kBlendJointSet]) {
    own_text(element, kBlendJoint, text_of(original, kBlendJoint));
  }
  const void* vtable = cloth ? cloth_count_vtable : skin_count_vtable;
  std::memcpy(count, &vtable, sizeof(vtable));
  const std::int32_t one = 1;
  std::memcpy(count + 8, &one, sizeof(one));
  std::memcpy(count + 12, &one, sizeof(one));
  std::memcpy(count + 16, &element, sizeof(element));
  shared[0] = element;
  shared[1] = count;
  return true;
}

// The name of the fitted file of `model` beside it.
std::string fitted_name(const Direction& direction, const std::string& model) {
  const std::size_t slash = model.find_last_of("/\\");
  const std::size_t name = slash == std::string::npos ? 0 : slash + 1;
  return model.substr(0, name) + direction.prefix + model.substr(name);
}

// The fitted files of an element provided, as mounted packs, written first when they are not kept
// from an earlier start. False when it stays as it is: another kind, another part, or a file of it
// that could not be fitted.
bool fit_element(Direction& direction, const std::string& file_path, const std::uint8_t* element,
                 bool cloth, FittedNames& names) {
  const std::string model = element[kModelSet] ? text_of(element, kModel) : "";
  const auto part = read<std::uint32_t>(element, kPart);
  if (model.empty() || !body_part(part) || !pak || binding_root.empty() || refit_folder().empty()) {
    return false;
  }
  const std::string folder = kCharacters + file_path;
  const std::string simulation =
      cloth && element[kSimulationSet] ? text_of(element, kSimulation) : "";
  names.model = fitted_name(direction, model);
  const std::string drawn = folder + names.model;
  std::string moved;
  if (!simulation.empty()) {
    names.simulation = fitted_name(direction, simulation);
    moved = folder + names.simulation;
  }
  // The two meshes of a cloth are made together: the joints of the drawn one follow the other.
  bool done = kept(drawn) && (moved.empty() || kept(moved));
  if (!done) {
    SimulatedMesh simulated;
    FitOptions options;
    options.lies_on_body = part == kNeck;
    options.is_simulated = true;
    done = moved.empty() || write_fitted(direction, folder + simulation, moved, options, simulated);
    options.is_simulated = false;
    done = done && write_fitted(direction, folder + model, drawn, options, simulated);
  }
  if (!done || (!moved.empty() && !mount_fitted(moved)) || !mount_fitted(drawn)) {
    log_line("REFIT %s%s not fitted (kept as made)", folder.c_str(), model.c_str());
    return false;
  }
  log_line("REFIT %s%s fitted to %s%s", folder.c_str(), model.c_str(), direction.wearer_name,
           moved.empty() ? "" : " with its simulated mesh");
  return true;
}

// The names of the groups in a subtree of a component's set, a space after each.
std::string group_names(const void* node) {
  if (!node || read<std::uint8_t>(node, kNodeIsHead) != 0) {
    return {};
  }
  const auto* group = read<const void*>(node, kNodeValue);
  return group_names(read<const void*>(node, kNodeLeft)) + text_of(group, kGroupName) + " " +
         group_names(read<const void*>(node, kNodeRight));
}

void hide_hose_waist(void* component) {
  if (!natives.name_hiding_groups) {
    return;
  }
  const auto* head = read<const void*>(component, kHidingGroups);
  const std::string names = group_names(read<const void*>(head, kNodeParent)) + kHoseWaist;
  struct {
    const char* characters;
    std::size_t length;
  } text{names.c_str(), names.size()};
  natives.name_hiding_groups(static_cast<std::uint8_t*>(component) + kHidingGroups, &text);
  log_line("REFIT %s hides: %s", text_of(component, kFilePath), names.c_str());
}

// The fitted copy of `component`; an empty one when nothing of it is refitted.
Fitted make_fitted(Direction& direction, void* component) {
  Fitted result;
  const std::string file_path = text_of(component, kFilePath);
  struct Swap {
    std::size_t index;
    void* shared[2];
  };
  std::vector<Swap> swaps;
  bool skirt = false;
  auto* begin = read<std::uint8_t*>(component, kElementsBegin);
  auto* end = read<std::uint8_t*>(component, kElementsEnd);
  std::size_t index = 0;
  for (auto* at = begin; at && at < end; at += 16, ++index) {
    auto* element = read<std::uint8_t*>(at, 0);
    if (!element) {
      continue;
    }
    const auto* vtable = read<const void*>(element, 0);
    const bool cloth = cloth_element_vtable && cloth_count_vtable && vtable == cloth_element_vtable;
    FittedNames names;
    if ((vtable != skin_element_vtable && !cloth) ||
        !fit_element(direction, file_path, element, cloth, names)) {
      continue;
    }
    Swap swap{index, {nullptr, nullptr}};
    if (!copy_element(element, cloth, names, swap.shared)) {
      continue;
    }
    swaps.push_back(swap);
    skirt = skirt || read<std::uint32_t>(element, kPart) == kWaist;
  }
  if (swaps.empty()) {
    return result;
  }
  using Clone = void*(__fastcall*)(void*, void**);
  void* clone[2] = {nullptr, nullptr};
  slot<Clone>(component, kCloneSlot * sizeof(void*))(component, clone);
  if (!clone[0]) {
    return result;
  }
  auto* clone_begin = read<std::uint8_t*>(clone[0], kElementsBegin);
  auto* clone_end = read<std::uint8_t*>(clone[0], kElementsEnd);
  for (const Swap& swap : swaps) {
    std::uint8_t* entry = clone_begin + swap.index * 16;
    if (entry + 16 > clone_end) {
      continue;
    }
    // The copy's entry held the original element; that reference is left to the original.
    std::memcpy(entry, swap.shared, sizeof(swap.shared));
  }
  if (skirt && direction.made_for == kFemale) {
    hide_hose_waist(clone[0]);
  }
  result.shared[0] = clone[0];
  result.shared[1] = clone[1];
  copies.insert(clone[0]);
  return result;
}

}  // namespace

bool install(const Natives& given, Logger logger) {
  natives = given;
  log_line = logger;
  if (!natives.image || !natives.allocate || !natives.string_init || !natives.string_assign) {
    return false;
  }
  clothing_vtable = vtable_of(kClothingType);
  skin_element_vtable = vtable_of(kSkinElementType);
  skin_count_vtable = vtable_of(kSkinCountType);
  cloth_element_vtable = vtable_of(kClothElementType);
  cloth_count_vtable = vtable_of(kClothCountType);
  if (!cloth_element_vtable || !cloth_count_vtable) {
    log_line("REFIT the cloth element was not found: cloth stays as made");
  }
  return clothing_vtable && skin_element_vtable && skin_count_vtable;
}

void set_pak(void* game_pak, const char* root) {
  pak = game_pak;
  binding_root = root ? root : "";
}

void* const* fitted_for(std::uint8_t wearer, void* const* component) {
  if (!clothing_vtable || !pak || !component || !component[0]) {
    return nullptr;
  }
  Direction& direction = wearer == kFemale ? for_women : for_men;
  void* object = component[0];
  const auto* bytes = static_cast<const std::uint8_t*>(object);
  if (read<const void*>(object, 0) != clothing_vtable || copies.count(object) != 0 ||
      !bytes[kGenderSet] || bytes[kGender] != direction.made_for) {
    return nullptr;
  }
  auto found = direction.fitted.find(object);
  if (found == direction.fitted.end()) {
    found = direction.fitted.emplace(object, make_fitted(direction, object)).first;
  }
  return found->second.shared[0] ? found->second.shared : nullptr;
}

}  // namespace kcds::runtime::appearance::refit::pieces
