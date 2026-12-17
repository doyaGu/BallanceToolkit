#!/usr/bin/env bash
set -euo pipefail

# Package a built `btk` Release binary into an end-user archive with
# README, LICENSE, shell completions, binary dependency audits, SHA-256
# checksum, and an out-of-checkout unpack smoke test.

usage() {
    cat <<'EOF'
Usage: scripts/package-release.sh --platform <linux-x64|macos-universal|windows-x64> \
                                  --build-dir <cmake-build-dir> \
                                  --out-dir <dist-dir> \
                                  [--version <X.Y.Z>]
EOF
}

PLATFORM=""
BUILD_DIR=""
OUT_DIR=""
VERSION=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --platform)  PLATFORM="$2"; shift 2 ;;
        --build-dir) BUILD_DIR="$2"; shift 2 ;;
        --out-dir)   OUT_DIR="$2"; shift 2 ;;
        --version)   VERSION="$2"; shift 2 ;;
        -h|--help)   usage; exit 0 ;;
        *)           echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

if [[ -z "$PLATFORM" || -z "$BUILD_DIR" || -z "$OUT_DIR" ]]; then
    usage >&2
    exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ -z "$VERSION" ]]; then
    VERSION="$(awk '/^project\(ballance_toolkit/ { p = 1 } p && $1 == "VERSION" { print $2; exit }' "$REPO_ROOT/CMakeLists.txt")"
fi
if [[ -z "$VERSION" ]]; then
    echo "Failed to determine version from CMakeLists.txt" >&2
    exit 1
fi

native_path() {
    if command -v cygpath >/dev/null 2>&1; then
        cygpath -m "$1"
    else
        printf '%s\n' "$1"
    fi
}

sha256_write() {
    local dir="$1"
    local file="$2"
    if command -v sha256sum >/dev/null 2>&1; then
        (cd "$dir" && sha256sum "$file" | sed 's/ \*/  /' > "${file}.sha256")
    else
        (cd "$dir" && shasum -a 256 "$file" | sed 's/ \*/  /' > "${file}.sha256")
    fi
}

sha256_verify() {
    local dir="$1"
    local sha_file="$2"
    if command -v sha256sum >/dev/null 2>&1; then
        (cd "$dir" && sha256sum -c "$sha_file")
    else
        (cd "$dir" && shasum -a 256 -c "$sha_file")
    fi
}

mkdir -p "$OUT_DIR"
OUT_DIR_ABS="$(cd "$OUT_DIR" && pwd)"
BUILD_DIR_ABS="$(cd "$BUILD_DIR" && pwd)"

WORK="$(mktemp -d "${TMPDIR:-/tmp}/btk-package.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT

INSTALL_DIR="$WORK/install"
cmake --install "$(native_path "$BUILD_DIR_ABS")" \
    --config Release \
    --prefix "$(native_path "$INSTALL_DIR")" \
    --component cli

IS_WINDOWS=0
BIN_NAME="btk"
case "$PLATFORM" in
    windows-*)
        IS_WINDOWS=1
        BIN_NAME="btk.exe"
        ;;
esac

BIN_SRC="$INSTALL_DIR/bin/$BIN_NAME"
if [[ ! -f "$BIN_SRC" ]]; then
    echo "Installed binary not found at $BIN_SRC" >&2
    exit 1
fi

# Strip debug symbols and re-sign where required.
case "$PLATFORM" in
    linux-*)
        strip "$BIN_SRC"
        ;;
    macos-*)
        strip -x "$BIN_SRC"
        codesign --force --sign - "$BIN_SRC"
        ;;
esac

# Audit binary portability / runtime dependencies.
case "$PLATFORM" in
    macos-universal)
        ARCHS="$(lipo -info "$BIN_SRC")"
        echo "macOS binary architectures: $ARCHS"
        if [[ "$ARCHS" != *arm64* || "$ARCHS" != *x86_64* ]]; then
            echo "Expected universal (arm64 + x86_64) binary, got: $ARCHS" >&2
            exit 1
        fi
        DEPS="$(otool -L "$BIN_SRC" | awk '/^\t/ {print $1}' | sort -u)"
        echo "macOS binary dependencies:"
        echo "$DEPS"
        while IFS= read -r dep; do
            [[ -z "$dep" ]] && continue
            case "$dep" in
                /usr/lib/libSystem.B.dylib|/usr/lib/libc++.1.dylib) ;;
                *)
                    echo "Unexpected macOS dynamic dependency: $dep" >&2
                    exit 1
                    ;;
            esac
        done <<< "$DEPS"
        ;;
    linux-*)
        DEPS="$(ldd "$BIN_SRC")"
        echo "Linux binary dependencies:"
        echo "$DEPS"
        if echo "$DEPS" | grep -qE 'libstdc\+\+\.so|libgcc_s\.so'; then
            echo "Unexpected dynamic C++/GCC runtime dependency in static-runtime Linux build" >&2
            exit 1
        fi
        ;;
    windows-*)
        DUMPBIN=""
        VSWHERE="/c/Program Files (x86)/Microsoft Visual Studio/Installer/vswhere.exe"
        if [[ -x "$VSWHERE" ]]; then
            FOUND="$("$VSWHERE" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -find "VC/Tools/MSVC/*/bin/Hostx64/x64/dumpbin.exe" | head -n 1 | tr -d '\r')"
            if [[ -n "$FOUND" ]]; then
                DUMPBIN="$FOUND"
            fi
        fi
        if [[ -z "$DUMPBIN" ]] && command -v dumpbin >/dev/null 2>&1; then
            DUMPBIN="$(command -v dumpbin)"
        fi
        if [[ -n "$DUMPBIN" ]]; then
            IMPORTS="$(MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*' "$DUMPBIN" -nologo -dependents "$(native_path "$BIN_SRC")" | tr -d '\r')"
            echo "Windows binary dependencies:"
            echo "$IMPORTS"
            if echo "$IMPORTS" | grep -qiE 'VCRUNTIME140|MSVCP140|ucrtbased|libwinpthread'; then
                echo "Unexpected VC++/MinGW runtime DLL dependency in static-runtime Windows build" >&2
                exit 1
            fi
        else
            echo "Warning: dumpbin not found; skipping Windows DLL dependency audit" >&2
        fi
        ;;
esac

PKG_NAME="btk-${VERSION}-${PLATFORM}"
STAGE_DIR="$WORK/stage/$PKG_NAME"
mkdir -p "$STAGE_DIR/completions"

cp "$BIN_SRC" "$STAGE_DIR/$BIN_NAME"
if [[ "$IS_WINDOWS" -eq 0 ]]; then
    chmod +x "$STAGE_DIR/$BIN_NAME"
fi
cp "$REPO_ROOT/README.md" "$REPO_ROOT/LICENSE" "$STAGE_DIR/"

# Generate shell completion scripts directly from the packaged binary.
"$STAGE_DIR/$BIN_NAME" completion zsh        > "$STAGE_DIR/completions/_btk"
"$STAGE_DIR/$BIN_NAME" completion bash       > "$STAGE_DIR/completions/btk.bash"
"$STAGE_DIR/$BIN_NAME" completion fish       > "$STAGE_DIR/completions/btk.fish"
"$STAGE_DIR/$BIN_NAME" completion powershell > "$STAGE_DIR/completions/btk.ps1"

for f in README.md LICENSE completions/_btk completions/btk.bash completions/btk.fish completions/btk.ps1; do
    if [[ ! -s "$STAGE_DIR/$f" ]]; then
        echo "Missing or empty packaged file: $f" >&2
        exit 1
    fi
done

# Create archive.
if [[ "$IS_WINDOWS" -eq 1 ]]; then
    ARCHIVE_NAME="${PKG_NAME}.zip"
    ARCHIVE_PATH="$OUT_DIR_ABS/$ARCHIVE_NAME"
    rm -f "$ARCHIVE_PATH" "${ARCHIVE_PATH}.sha256"
    (cd "$WORK/stage" && cmake -E tar cf "$(native_path "$ARCHIVE_PATH")" --format=zip "$PKG_NAME")
else
    ARCHIVE_NAME="${PKG_NAME}.tar.gz"
    ARCHIVE_PATH="$OUT_DIR_ABS/$ARCHIVE_NAME"
    rm -f "$ARCHIVE_PATH" "${ARCHIVE_PATH}.sha256"
    (cd "$WORK/stage" && cmake -E tar czf "$(native_path "$ARCHIVE_PATH")" --format=gnutar "$PKG_NAME")
fi

sha256_write "$OUT_DIR_ABS" "$ARCHIVE_NAME"

# End-user verification: verify checksum, extract outside checkout, and run smoke tests.
sha256_verify "$OUT_DIR_ABS" "${ARCHIVE_NAME}.sha256"

SMOKE_DIR="$WORK/smoke"
mkdir -p "$SMOKE_DIR"
(cd "$SMOKE_DIR" && cmake -E tar xf "$(native_path "$ARCHIVE_PATH")")

SMOKE_ROOT="$SMOKE_DIR/$PKG_NAME"
SMOKE_BIN="$SMOKE_ROOT/$BIN_NAME"
for f in "$BIN_NAME" README.md LICENSE completions/_btk completions/btk.bash completions/btk.fish completions/btk.ps1; do
    if [[ ! -s "$SMOKE_ROOT/$f" ]]; then
        echo "Extracted archive missing or empty file: $f" >&2
        exit 1
    fi
done

GOT_VER="$("$SMOKE_BIN" --version | tr -d '\r')"
if [[ "$GOT_VER" != "btk $VERSION" ]]; then
    echo "Version mismatch: expected 'btk $VERSION', got '$GOT_VER'" >&2
    exit 1
fi

(
    cd "$SMOKE_DIR"
    "$SMOKE_BIN" pieces --json > /dev/null
    "$SMOKE_BIN" new demo --template route
    "$SMOKE_BIN" build demo/route.json -o built
    test -s built/manifest.json
)

echo "Packaged and verified: $ARCHIVE_PATH"
ls -lh "$ARCHIVE_PATH" "${ARCHIVE_PATH}.sha256"
cat "${ARCHIVE_PATH}.sha256"
