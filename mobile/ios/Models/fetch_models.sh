#!/usr/bin/env bash
# Fetch the phone's vision model (Cactus Compute Mirage) and the Cactus iOS runtime from Hugging Face.
# Pinned revisions, SHA-256 checked. The binaries are not in git (see the repo .gitignore); run this after a clone.
set -euo pipefail
cd "$(dirname "$0")"
MIRAGE_REV=3d03cee88c0acbe4e71b94b567ab14e6e55f40c9
CACTUS_REV=1a028f5a3972b67dd8d8752f882113d475e7ec4c   # runtime 4.0.0
get() {  # url, path, sha256
  mkdir -p "$(dirname "$2")"
  if [ ! -f "$2" ] || ! echo "$3  $2" | sha256sum -c --quiet 2>/dev/null; then
    curl -fsSL -o "$2" "$1"
    echo "$3  $2" | sha256sum -c --quiet
  fi
  echo "ok  $2"
}
M=https://huggingface.co/Cactus-Compute/mirage/resolve/$MIRAGE_REV
C=https://huggingface.co/Cactus-Compute/cactus/resolve/$CACTUS_REV/releases/4.0.0
get $M/mirage.cact mirage/mirage.cact 4249a0f7515272ff76b9414bec17d7e7daf84b15b66c7fb4f17fce1e66f9f237
get $C/ios-arm64/libcactus.a cactus/ios-arm64/libcactus.a 45e3832c6ed61fc00981e17a0ad7d1ffb795a8e98baf52cee9deb8b9d75c1991
get $C/ios-sim-arm64/libcactus.a cactus/ios-sim-arm64/libcactus.a b228f1577dabec63a51b1d57b74a232ddf404e21168643dd083ebe22fb2b9b98
