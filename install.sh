#!/bin/sh
# Kyrn — Pure-Rust True B-Rep / NURBS CAD Engine
# One-command verified POSIX installer for macOS (arm64) & Linux (x86_64).
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/bary-lab/kyrn/main/install.sh | sh
# Options:
#   KYRN_INSTALL_DIR=/custom/bin   (default: $HOME/.local/bin)
#   KYRN_VERSION=v4.7.0            (default: latest GitHub release)

set -eu

REPO="bary-lab/kyrn"
INSTALL_DIR="${KYRN_INSTALL_DIR:-$HOME/.local/bin}"

need_cmd() {
    if ! command -v "$1" >/dev/null 2>&1; then
        printf 'kyrn installer error: required command "%s" not found\n' "$1" >&2
        exit 1
    fi
}

need_cmd curl
need_cmd tar
need_cmd uname
need_cmd mktemp

OS="$(uname -s)"
ARCH="$(uname -m)"

case "${OS}" in
    Darwin)
        case "${ARCH}" in
            arm64|aarch64) TARGET="macos-arm64" ;;
            *)
                printf 'kyrn installer error: unsupported macOS architecture "%s" (prebuilt: macos-arm64)\n' "${ARCH}" >&2
                exit 1
                ;;
        esac
        ;;
    Linux)
        case "${ARCH}" in
            x86_64|amd64) TARGET="linux-x86_64" ;;
            *)
                printf 'kyrn installer error: unsupported Linux architecture "%s" (prebuilt: linux-x86_64)\n' "${ARCH}" >&2
                exit 1
                ;;
        esac
        ;;
    *)
        printf 'kyrn installer error: unsupported OS "%s" (use install.ps1 on Windows)\n' "${OS}" >&2
        exit 1
        ;;
esac

if [ -n "${KYRN_VERSION:-}" ]; then
    TAG="${KYRN_VERSION}"
else
    LATEST_URL="$(curl -fsSLI --retry 3 --retry-delay 1 -o /dev/null -w '%{url_effective}' "https://github.com/${REPO}/releases/latest")"
    TAG="${LATEST_URL##*/}"
    if [ -z "${TAG}" ] || [ "${TAG}" = "latest" ]; then
        printf 'kyrn installer error: failed to resolve latest release tag from GitHub\n' >&2
        exit 1
    fi
fi

STAGE="kyrn-${TAG}-${TARGET}"
ARCHIVE="${STAGE}.tar.gz"
BASE_URL="https://github.com/${REPO}/releases/download/${TAG}"

TMPDIR="$(mktemp -d)"
trap 'rm -rf "${TMPDIR}"' EXIT INT TERM

printf 'Downloading Kyrn %s (%s)...\n' "${TAG}" "${TARGET}"
curl -fsSL --retry 3 --retry-delay 1 "${BASE_URL}/${ARCHIVE}" -o "${TMPDIR}/${ARCHIVE}"
curl -fsSL --retry 3 --retry-delay 1 "${BASE_URL}/SHA256SUMS.txt" -o "${TMPDIR}/SHA256SUMS.txt"

EXPECTED_SHA="$(awk -v f="${ARCHIVE}" '$2 == f { print $1; exit }' "${TMPDIR}/SHA256SUMS.txt")"
if [ -z "${EXPECTED_SHA}" ]; then
    printf 'kyrn installer error: %s not found in SHA256SUMS.txt\n' "${ARCHIVE}" >&2
    exit 1
fi

if command -v sha256sum >/dev/null 2>&1; then
    ACTUAL_SHA="$(sha256sum "${TMPDIR}/${ARCHIVE}" | awk '{ print $1 }')"
elif command -v shasum >/dev/null 2>&1; then
    ACTUAL_SHA="$(shasum -a 256 "${TMPDIR}/${ARCHIVE}" | awk '{ print $1 }')"
else
    printf 'kyrn installer error: neither sha256sum nor shasum found for SHA-256 verification\n' >&2
    exit 1
fi

if [ "${ACTUAL_SHA}" != "${EXPECTED_SHA}" ]; then
    printf 'kyrn installer error: SHA-256 mismatch!\n  expected: %s\n  actual:   %s\n' "${EXPECTED_SHA}" "${ACTUAL_SHA}" >&2
    exit 1
fi
printf 'Verified SHA-256: %s\n' "${ACTUAL_SHA}"

tar -xzf "${TMPDIR}/${ARCHIVE}" -C "${TMPDIR}"
mkdir -p "${INSTALL_DIR}"

cp "${TMPDIR}/${STAGE}/kyrn" "${INSTALL_DIR}/kyrn"
chmod 755 "${INSTALL_DIR}/kyrn"

if [ -f "${TMPDIR}/${STAGE}/kyrn-lite" ]; then
    cp "${TMPDIR}/${STAGE}/kyrn-lite" "${INSTALL_DIR}/kyrn-lite"
    chmod 755 "${INSTALL_DIR}/kyrn-lite"
fi

printf 'Installed kyrn and kyrn-lite to %s\n' "${INSTALL_DIR}"
"${INSTALL_DIR}/kyrn" --version

case ":${PATH}:" in
    *":${INSTALL_DIR}:"*) ;;
    *)
        printf '\nNote: add %s to your PATH:\n  export PATH="%s:$PATH"\n' "${INSTALL_DIR}" "${INSTALL_DIR}"
        ;;
esac
