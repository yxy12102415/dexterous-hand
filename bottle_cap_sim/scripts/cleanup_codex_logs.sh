#!/usr/bin/env bash
set -euo pipefail

CODEX_DIR="${HOME}/.codex"
DB="${CODEX_DIR}/logs_2.sqlite"
BACKUP_DIR="/data/projects/dexterous-hand/codex_log_backup"
STAMP="$(date +%Y%m%d-%H%M%S)"
BACKUP="${BACKUP_DIR}/logs_2.${STAMP}.sqlite"

if pgrep -x codex >/dev/null; then
  echo "Codex is still running. Close all VS Code windows, then run this script again."
  pgrep -a -x codex
  exit 1
fi

mkdir -p "${BACKUP_DIR}"

DB="${DB}" BACKUP="${BACKUP}" python3 - <<'PY'
import os
import sqlite3

db_path = os.environ["DB"]
backup_path = os.environ["BACKUP"]

source = sqlite3.connect(db_path, timeout=30)
backup = sqlite3.connect(backup_path)
with backup:
    source.backup(backup)
backup.close()

before = source.execute(
    "SELECT COUNT(*), COALESCE(SUM(estimated_bytes), 0) FROM logs"
).fetchone()

with source:
    source.execute("DELETE FROM logs WHERE level IN ('TRACE', 'DEBUG')")

source.execute("PRAGMA wal_checkpoint(TRUNCATE)")
source.execute("VACUUM")
source.execute("PRAGMA wal_checkpoint(TRUNCATE)")

after = source.execute(
    "SELECT COUNT(*), COALESCE(SUM(estimated_bytes), 0) FROM logs"
).fetchone()
source.close()

print(f"Backup: {backup_path}")
print(f"Rows: {before[0]} -> {after[0]}")
print(f"Estimated log bytes: {before[1]} -> {after[1]}")
PY

du -h "${DB}" "${BACKUP}"
