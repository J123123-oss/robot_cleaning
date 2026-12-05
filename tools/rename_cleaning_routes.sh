#!/usr/bin/env bash
# Rename legacy component-based cleaning routes to area-based names.
# Usage: tools/rename_cleaning_routes.sh [repo_root] [local_backup_dir]
set -euo pipefail

ROOT="${1:-$(cd "$(dirname "$0")/.." && pwd)}"
BACKUP_DIR="${2:-}"
CLEANING_DIR="$ROOT/src/rtk_nav/rtk_nav/cleaning_path"
CONFIG_DIR="$ROOT/src/rtk_nav/rtk_nav/config"

declare -A ROUTES=(
  ["005-8-7"]="005-LargeWarehouse"
  ["006-5-6"]="006-SmallWarehouse"
  ["010-15"]="010-Silo-Slope"
  ["011-16"]="011-Silo"
)

for old_name in "${!ROUTES[@]}"; do
  new_name="${ROUTES[$old_name]}"

  for suffix in txt fence.json; do
    old_file="$CLEANING_DIR/$old_name.$suffix"
    new_file="$CLEANING_DIR/$new_name.$suffix"
    if [[ -f "$old_file" ]]; then
      mv -f "$old_file" "$new_file"
      echo "renamed $old_file -> $new_file"
    fi
    if [[ -n "$BACKUP_DIR" && -f "$BACKUP_DIR/$old_name.$suffix" ]]; then
      cp -f "$BACKUP_DIR/$old_name.$suffix" "$new_file"
      echo "restored local $old_name.$suffix -> $new_file"
    fi
  done

  old_config="$CONFIG_DIR/$old_name.yaml"
  new_config="$CONFIG_DIR/$new_name.yaml"
  if [[ -f "$old_config" ]]; then
    mv -f "$old_config" "$new_config"
    echo "renamed $old_config -> $new_config"
  fi

  # Remove stale legacy files after the new names have been populated.
  rm -f "$CLEANING_DIR/$old_name.txt" \
        "$CLEANING_DIR/$old_name.fence.json" \
        "$CONFIG_DIR/$old_name.yaml"
done

echo "route rename complete"
