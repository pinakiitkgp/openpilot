#!/bin/sh
set -eu

if [ "$#" -lt 2 ] || [ "$#" -gt 3 ]; then
  echo "Usage: $0 <APPLE_TEAM_ID> <BUNDLE_ID_PREFIX> [--no-push]" >&2
  echo "Example: $0 ABCDE12345 com.pinak.starpilot --no-push" >&2
  exit 1
fi

TEAM_ID="$1"
BUNDLE_ID="$2"
NO_PUSH="${3:-}"

if ! printf '%s' "$TEAM_ID" | grep -Eq '^[A-Za-z0-9]{10}$'; then
  echo "Error: APPLE_TEAM_ID must be 10 alphanumeric characters (got '$TEAM_ID')." >&2
  exit 1
fi

if ! printf '%s' "$BUNDLE_ID" | grep -Eq '^[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)+$'; then
  echo "Error: BUNDLE_ID_PREFIX must be reverse-DNS format like com.yourname.starpilot (got '$BUNDLE_ID')." >&2
  exit 1
fi

if [ -n "$NO_PUSH" ] && [ "$NO_PUSH" != "--no-push" ]; then
  echo "Error: Unknown third argument '$NO_PUSH'. Only --no-push is supported." >&2
  exit 1
fi

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
PBXPROJ="$SCRIPT_DIR/GalaxyBluetooth.xcodeproj/project.pbxproj"
CARPLAY_ENT="$SCRIPT_DIR/GalaxyBluetooth/CarPlay.entitlements"
SHARE_ENT="$SCRIPT_DIR/StarPilotShare/StarPilotShare.entitlements"
SHARE_RELAY="$SCRIPT_DIR/GalaxyBluetooth/ShareRelay.swift"

for f in "$PBXPROJ" "$CARPLAY_ENT" "$SHARE_ENT" "$SHARE_RELAY"; do
  if [ ! -f "$f" ]; then
    echo "Error: Expected file not found: $f" >&2
    exit 1
  fi
done

TEAM_ID="$TEAM_ID" BUNDLE_ID="$BUNDLE_ID" perl -i -pe '
  s/5P9DLC338G/$ENV{TEAM_ID}/g;
  s/link\.galaxy\.bluetooth\.natehuby76/$ENV{BUNDLE_ID}/g;
' "$PBXPROJ"

BUNDLE_ID="$BUNDLE_ID" perl -i -pe '
  s/link\.galaxy\.bluetooth\.natehuby76/$ENV{BUNDLE_ID}/g;
' "$CARPLAY_ENT" "$SHARE_ENT" "$SHARE_RELAY"

if [ "$NO_PUSH" = "--no-push" ]; then
  perl -i -0777 -pe '
    s/\n[ \t]*<key>aps-environment<\/key>\s*\n[ \t]*<string>\$\(APS_ENVIRONMENT\)<\/string>//g;
  ' "$CARPLAY_ENT"
fi

echo "Updated local signing configuration:"
echo "  Team ID:    $TEAM_ID"
echo "  App ID:     $BUNDLE_ID"
echo "  Share ID:   $BUNDLE_ID.share"
echo "  App Group:  group.$BUNDLE_ID"
if [ "$NO_PUSH" = "--no-push" ]; then
  echo "  Push Ent:   removed (aps-environment)"
fi
echo ""
echo "Tip: keep these local signing edits untracked on this branch before pulling future updates, or run:"
echo "  git update-index --skip-worktree carplay-live-view/GalaxyBluetooth.xcodeproj/project.pbxproj carplay-live-view/GalaxyBluetooth/CarPlay.entitlements carplay-live-view/StarPilotShare/StarPilotShare.entitlements carplay-live-view/GalaxyBluetooth/ShareRelay.swift"
