#!/usr/bin/env bash
# Signs macOS arm64 overlay binaries with Apple Developer ID and produces an
# Ed25519-signed overlay-manifest.json + overlay-manifest.json.sig for
# SpecialOperations/voile-lkd releases using the local-only macOS Keychain key.
#
# Usage:
#   ./scripts/sign-overlay-manifest.sh --tag v0.1.24-metalfx --dir /path/to/assets [--sign-binaries] [--print-rust]
set -euo pipefail

TAG=""
DIR=""
SIGN_BINARIES=0
PRINT_RUST=0
SIGN_IDENTITY="${OBELISK_CODESIGN_IDENTITY:-Developer ID Application: ETHAN ANGELO BAHR (V2HZFA9C59)}"
TEAM_ID="${OBELISK_TEAM_ID:-V2HZFA9C59}"
KEYCHAIN_SERVICE="ObeliskFXOverlaySigningKey"
KEYCHAIN_ACCOUNT="SpecialOperations/voile-lkd"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --tag) TAG="$2"; shift 2 ;;
        --dir) DIR="$2"; shift 2 ;;
        --sign-binaries) SIGN_BINARIES=1; shift ;;
        --print-rust) PRINT_RUST=1; shift ;;
        *) echo "Unknown arg: $1" >&2; exit 2 ;;
    esac
done

if [[ -z "$TAG" || -z "$DIR" || ! -d "$DIR" ]]; then
    echo "Usage: $0 --tag <vX.Y.Z-metalfx> --dir <assets_dir> [--sign-binaries] [--print-rust]" >&2
    exit 2
fi

ARM64_BINARIES=(
    "wsd-arm64"
    "fexdarwin-run-arm64"
    "virgl_render_server-arm64"
    "libvirglrenderer.1.dylib-arm64"
    "dxmt-native-arm64"
)

if [[ "$SIGN_BINARIES" -eq 1 ]]; then
    echo "==> Signing macOS arm64 overlay binaries with: $SIGN_IDENTITY"
    for bin in "${ARM64_BINARIES[@]}"; do
        p="$DIR/$bin"
        if [[ -f "$p" ]]; then
            chmod 755 "$p"
            # Sign with Developer ID + secure timestamp, without Hardened Runtime so
            # fexdarwin-run JIT and base Voile ad-hoc dylib loading remain compatible.
            /usr/bin/codesign --force --sign "$SIGN_IDENTITY" --timestamp "$p"
            /usr/bin/codesign --verify --verbose=1 \
                -R "=anchor apple generic and certificate leaf[subject.OU] = $TEAM_ID" "$p"
            shasum -a 256 "$p" | awk -v name="$bin" '{print $1 "  " name}' > "$p.sha256"
        fi
    done
fi

# Refresh .sha256 sidecars for every asset in DIR so legacy v0.7.2 clients stay compatible.
for f in "$DIR"/*; do
    base="$(basename "$f")"
    case "$base" in
        *.sha256|overlay-manifest.json|overlay-manifest.json.sig) continue ;;
    esac
    if [[ -f "$f" ]]; then
        shasum -a 256 "$f" | awk -v name="$base" '{print $1 "  " name}' > "$f.sha256"
    fi
done

echo "==> Building overlay-manifest.json for $TAG"
python3 - "$TAG" "$DIR" "$PRINT_RUST" <<'PY'
import hashlib, json, pathlib, sys

tag, dir_path, print_rust = sys.argv[1], pathlib.Path(sys.argv[2]), sys.argv[3] == "1"
base_url = f"https://github.com/SpecialOperations/voile-lkd/releases/download/{tag}"

mapping = [
    ("wsd", "wsd-arm64", True),
    ("fexdarwin_run", "fexdarwin-run-arm64", False),
    ("virgl_render_server", "virgl_render_server-arm64", False),
    ("libvirglrenderer", "libvirglrenderer.1.dylib-arm64", False),
    ("dxmt_native", "dxmt-native-arm64", False),
    ("neptune_windows", "neptune-windows-x86_64.tar.gz", False),
    ("gst_rtsp_root", "gst-rtsp-root-x86_64.tar.gz", False),
    ("wine_media_clipboard", "wine-media-clipboard-x86_64.tar.gz", False),
    ("proton_experimental", "wine-proton-experimental-x86_64.tar.gz", False),
    ("proton_ge", "wine-proton-ge-x86_64.tar.gz", False),
]

release = {"tag": tag}
for field, filename, required in mapping:
    p = dir_path / filename
    if not p.is_file():
        if required:
            sys.exit(f"Missing required asset: {p}")
        release[field] = None
        continue
    data = p.read_bytes()
    release[field] = {
        "url": f"{base_url}/{filename}",
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }

manifest = {"format": 1, "release": release}
out = dir_path / "overlay-manifest.json"
out.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
print(f"Wrote {out} ({out.stat().st_size} bytes)")

if print_rust:
    print("\n--- Rust built_in() values ---")
    for field, filename, required in mapping:
        item = release[field]
        if item is None:
            continue
        size_fmt = f"{item['size']:,}".replace(",", "_")
        print(f"  {field}: {filename} | size={size_fmt} | sha256={item['sha256']}")
PY

echo "==> Signing overlay-manifest.json with macOS Keychain Ed25519 key ($KEYCHAIN_SERVICE)"
/usr/bin/swift - "$DIR/overlay-manifest.json" "$DIR/overlay-manifest.json.sig" "$KEYCHAIN_SERVICE" "$KEYCHAIN_ACCOUNT" <<'SWIFT'
import CryptoKit
import Foundation
import Security

let args = CommandLine.arguments
let manifestPath = args[1]
let sigPath = args[2]
let service = args[3]
let account = args[4]

let query: [String: Any] = [
    kSecClass as String: kSecClassGenericPassword,
    kSecAttrService as String: service,
    kSecAttrAccount as String: account,
    kSecReturnData as String: true,
    kSecMatchLimit as String: kSecMatchLimitOne,
]
var item: CFTypeRef?
let status = SecItemCopyMatching(query as CFDictionary, &item)
guard status == errSecSuccess, let raw = item as? Data,
      let b64 = String(data: raw, encoding: .utf8)?.trimmingCharacters(in: .whitespacesAndNewlines),
      let seed = Data(base64Encoded: b64), seed.count == 32 else {
    fputs("Failed to load Ed25519 signing key from macOS Keychain (\(service)/\(account)): status=\(status)\n", stderr)
    exit(1)
}

let key = try Curve25519.Signing.PrivateKey(rawRepresentation: seed)
let manifestBytes = try Data(contentsOf: URL(fileURLWithPath: manifestPath))
var payload = Data("obelisk-fx-overlay-manifest-v1\n".utf8)
payload.append(manifestBytes)
let signature = try key.signature(for: payload)

guard key.publicKey.isValidSignature(signature, for: payload) else {
    fputs("Self-verification failed!\n", stderr)
    exit(1)
}

let sigOut = signature.base64EncodedString() + "\n"
try Data(sigOut.utf8).write(to: URL(fileURLWithPath: sigPath))
print("Signed \(sigPath) with public key \(key.publicKey.rawRepresentation.base64EncodedString())")
SWIFT
