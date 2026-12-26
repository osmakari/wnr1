#include "storage.h"

#ifdef ARDUINO
#include <Preferences.h>

namespace {
constexpr const char* kNamespace = "wnr1";
constexpr const char* kKeyBlob   = "cfg_v1";
constexpr uint32_t    kMagic     = 0x574E5231UL;  // "WNR1"

struct StoredRecord {
  uint32_t      magic;
  MachineConfig cfg;
};
}  // namespace

namespace wnr1_storage {

bool loadConfig(MachineConfig& out_cfg) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) {
    out_cfg = MachineConfig::defaults();
    return false;
  }
  StoredRecord rec{};
  const size_t n = prefs.getBytes(kKeyBlob, &rec, sizeof(rec));
  prefs.end();

  if (n != sizeof(rec) || rec.magic != kMagic) {
    out_cfg = MachineConfig::defaults();
    return false;
  }
  out_cfg = rec.cfg;
  return true;
}

bool saveConfig(const MachineConfig& cfg) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) {
    return false;
  }
  StoredRecord rec{kMagic, cfg};
  const size_t written = prefs.putBytes(kKeyBlob, &rec, sizeof(rec));
  prefs.end();
  return written == sizeof(rec);
}

}  // namespace wnr1_storage

#else

namespace wnr1_storage {

bool loadConfig(MachineConfig& out_cfg) {
  out_cfg = MachineConfig::defaults();
  return false;
}

bool saveConfig(const MachineConfig& cfg) {
  (void)cfg;
  return true;
}

}  // namespace wnr1_storage

#endif
