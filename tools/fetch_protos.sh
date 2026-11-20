#!/usr/bin/env bash
# Download the Pioneer 3-AT model from the official Webots repository into protos/.
# Not committed: the model is licensed for use with Webots only (https://cyberbotics.com/webots_assets_license).
# Needed because Webots' bundled Qt has no working TLS on macOS 27, so it cannot fetch PROTOs itself.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
B=https://raw.githubusercontent.com/cyberbotics/webots/76c14a842eba61ea4ac3ec9f13639304b80ef056/projects/robots/adept/pioneer3/protos
D="$ROOT/protos/pioneer3"
mkdir -p "$D/textures"
for f in Pioneer3at.proto Pioneer3DistanceSensor.proto; do curl -sSfL -o "$D/$f" "$B/$f"; done
for t in cross_tire_base_color cross_tire_normal cross_tire_occlusion body_3at_base_color body_3at_normal \
         body_3at_occlusion body_3at_roughness top_3at_base_color honeycomb_base_color honeycomb_normal; do
  curl -sSfL -o "$D/textures/$t.jpg" "$B/textures/$t.jpg"
done
echo "protos ready in $D"
