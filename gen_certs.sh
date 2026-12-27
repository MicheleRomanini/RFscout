#!/usr/bin/env bash
# Regenerate the local HTTPS certificate used by server.py.
# Usage: ./gen_certs.sh [extra LAN IP ...]
# The local CA (ca.pem/ca.key) is kept if it already exists so phones and
# computers that trust it only need to be set up once; the leaf certificate
# (cert.pem/key.pem) is reissued with the current machine's addresses.
set -euo pipefail
cd "$(dirname "$0")"

SAN="DNS:localhost,DNS:$(hostname),IP:127.0.0.1,IP:::1"
add_ip() {
  local ip="$1"
  [[ -z "$ip" || "$ip" == 127.* || "$SAN" == *"IP:$ip"* ]] && return 0
  SAN+=",IP:$ip"
}
for ip in "$@"; do add_ip "$ip"; done
for ip in $(hostname -I 2>/dev/null || true); do add_ip "$ip"; done

if [ ! -s ca.key ] || [ ! -s ca.pem ]; then
  echo "Creating local CA (ca.pem/ca.key)..."
  openssl req -x509 -newkey rsa:2048 -nodes -days 3650 -sha256 \
    -keyout ca.key -out ca.pem -subj "/CN=RF Scout Local CA" \
    -addext "basicConstraints=critical,CA:TRUE,pathlen:0" \
    -addext "keyUsage=critical,keyCertSign,cRLSign"
  chmod 600 ca.key
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

echo "Issuing server certificate for: $SAN"
openssl req -new -newkey rsa:2048 -nodes \
  -keyout key.pem -out "$tmp/leaf.csr" -subj "/CN=rf-scout.local"

cat > "$tmp/leaf.ext" <<EOF
basicConstraints=critical,CA:FALSE
keyUsage=critical,digitalSignature,keyEncipherment
extendedKeyUsage=serverAuth
subjectAltName=$SAN
EOF

openssl x509 -req -in "$tmp/leaf.csr" -CA ca.pem -CAkey ca.key \
  -set_serial "0x$(openssl rand -hex 16)" -days 825 -sha256 \
  -extfile "$tmp/leaf.ext" -out cert.pem

chmod 600 key.pem
echo "Done: ca.pem, cert.pem, key.pem"
echo "Install ca.pem on phones/computers that should trust this server."
