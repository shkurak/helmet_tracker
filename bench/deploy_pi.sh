#!/usr/bin/env bash
# Deploy active Python/shell files to the helmet Pi (~/mavic_finder) and verify md5sums.
#
# Usage:
#   bench/deploy_pi.sh                        # deploy default active src/ runtime files to ssh alias 'helmet'
#   bench/deploy_pi.sh --host 10.x.y.z        # phone hotspot: use 'ssh -o HostName=10.x.y.z helmet'
#   bench/deploy_pi.sh --bench                # also include bench/*.py verification scripts
#   bench/deploy_pi.sh --restart              # restart helmet-scan.service after verified copy
#   bench/deploy_pi.sh --dry-run              # syntax-check and print target/files without touching SSH
#   bench/deploy_pi.sh src/head_app.py        # deploy only explicit repo-relative path(s)
set -euo pipefail

cd "$(dirname "$0")/.."

HOST="helmet"
INCLUDE_BENCH=0
RESTART=0
DRY_RUN=0
FILES=()

DEFAULT_FILES=(
    src/head_app.py
    src/df_live.py
    src/band_scan.py
    src/imu_pi.py
    src/c3.py
    src/head_web.py
    src/scan_web.py
    src/helmet_scan.sh
    src/helmet-scan.service
)

while [ $# -gt 0 ]; do
    case "$1" in
        --host)
            [ $# -ge 2 ] || { echo "error: --host requires an argument" >&2; exit 2; }
            HOST="$2"
            shift 2
            ;;
        --bench)
            INCLUDE_BENCH=1
            shift
            ;;
        --restart)
            RESTART=1
            shift
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        -h|--help)
            sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        --)
            shift
            FILES+=("$@")
            break
            ;;
        -*)
            echo "error: unknown option: $1" >&2
            exit 2
            ;;
        *)
            FILES+=("$1")
            shift
            ;;
    esac
done

if [ ${#FILES[@]} -eq 0 ]; then
    FILES=("${DEFAULT_FILES[@]}")
    if [ "$INCLUDE_BENCH" -eq 1 ]; then
        FILES+=(bench/*.py)
    fi
fi

PY_FILES=()
for f in "${FILES[@]}"; do
    [ -f "$f" ] || { echo "error: file not found: $f" >&2; exit 1; }
    case "$f" in
        *.py) PY_FILES+=("$f") ;;
    esac
done

if [ ${#PY_FILES[@]} -gt 0 ]; then
    python3 -m py_compile "${PY_FILES[@]}"
fi

SSH_CMD=(ssh)
if [[ "$HOST" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
    SSH_CMD+=(-o "HostName=$HOST" helmet)
else
    SSH_CMD+=("$HOST")
fi

echo "Target: ${SSH_CMD[*]}:~/mavic_finder"
echo "Files (${#FILES[@]}): ${FILES[*]}"

if [ "$DRY_RUN" -eq 1 ]; then
    [ "$RESTART" -eq 1 ] && echo "Would restart: sudo systemctl restart helmet-scan"
    echo "(dry-run: py_compile passed, no SSH commands run)"
    exit 0
fi

tar cf - "${FILES[@]}" | "${SSH_CMD[@]}" 'tar xf - -C mavic_finder'

# Verify local vs remote checksums
LOCAL_MD5=$(md5sum "${FILES[@]}" | sort)
REMOTE_ARGS=$(printf ' %q' "${FILES[@]}")
REMOTE_MD5=$("${SSH_CMD[@]}" "cd mavic_finder && md5sum$REMOTE_ARGS" | sort)

if [ "$LOCAL_MD5" != "$REMOTE_MD5" ]; then
    echo "ERROR: md5sum mismatch after deploy!" >&2
    diff -u <(printf '%s\n' "$LOCAL_MD5") <(printf '%s\n' "$REMOTE_MD5") >&2 || true
    exit 1
fi
echo "Verified md5sum for ${#FILES[@]} file(s)."

if [ "$RESTART" -eq 1 ]; then
    "${SSH_CMD[@]}" 'sudo systemctl restart helmet-scan && systemctl is-active helmet-scan'
fi
