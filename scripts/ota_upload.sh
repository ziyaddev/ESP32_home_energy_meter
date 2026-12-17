#!/bin/sh
# OTA upload through the EspDash /update route. Usage: ota_upload.sh <firmware.bin> <host|ip>
# The basic-auth login is DASH_USER / DASH_PASSWORD from include/credentials.h (gitignored).
# It is passed to curl on stdin, so it never shows up on the command line or in `ps`.
set -eu
BIN=$1
HOST=$2
CREDS="$(dirname "$0")/../include/credentials.h"

get() { sed -n "s/^[[:space:]]*#define[[:space:]]\{1,\}$1[[:space:]]\{1,\}\"\(.*\)\".*/\1/p" "$CREDS"; }
USER_=$(get DASH_USER)
PASS_=$(get DASH_PASSWORD)
if [ -z "$USER_" ] || [ -z "$PASS_" ]; then
  echo "DASH_USER / DASH_PASSWORD introuvables dans $CREDS" >&2; exit 1
fi
case "$USER_$PASS_" in
  *\\*) echo "Évite \\ et \" dans DASH_USER / DASH_PASSWORD (échappements C non gérés ici)" >&2; exit 1 ;;
esac
esc() { printf '%s' "$1" | sed 's/[\\"]/\\&/g'; }

echo "OTA -> http://$HOST/update ($(wc -c < "$BIN") octets)"
RESULT=$(printf 'user = "%s:%s"\n' "$(esc "$USER_")" "$(esc "$PASS_")" |
  curl --config - --fail --show-error --silent --max-time 180 \
    -F "firmware=@$BIN;type=application/octet-stream" "http://$HOST/update")
if [ "$RESULT" = "OK" ]; then
  echo "OTA OK : la carte redémarre sur le nouveau firmware."
else
  echo "OTA échouée : réponse « $RESULT »" >&2
  exit 1
fi
