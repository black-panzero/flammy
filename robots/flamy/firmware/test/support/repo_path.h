// Locate files in the Perceptx repo from the native tests, independent of the
// working directory (plain g++ runner or `pio test`).
#pragma once

#include <cstdio>
#include <cstdlib>
#include <string>

namespace repo {

inline bool exists(const std::string& p) {
  FILE* f = std::fopen(p.c_str(), "rb");
  if (!f) return false;
  std::fclose(f);
  return true;
}

// rel: path relative to the repo root, e.g. "protocol/test_vectors.json".
inline std::string find(const char* rel) {
  std::string r(rel);
  if (const char* env = std::getenv("PERCEPTX_ROOT")) {
    if (exists(std::string(env) + "/" + r)) return std::string(env) + "/" + r;
  }
  // From this header: <root>/robots/flamy/firmware/test/support/repo_path.h
  std::string here(__FILE__);
  size_t cut = here.rfind("/robots/flamy/firmware/");
  if (cut != std::string::npos && exists(here.substr(0, cut) + "/" + r))
    return here.substr(0, cut) + "/" + r;
  const char* ups[] = {"", "../", "../../", "../../../", "../../../../", "../../../../../"};
  for (const char* u : ups)
    if (exists(std::string(u) + r)) return std::string(u) + r;
  return std::string();
}

}  // namespace repo
