#!/bin/bash
# Fix missing SSH host keys on ROBOTIS-OP2 "Bill"
# Run as: sudo bash fix_ssh_keys.sh

set -e

echo "=== Generating SSH host keys ==="

if [ "$(id -u)" -ne 0 ]; then
    echo "ERROR: Must run as root. Use: sudo bash fix_ssh_keys.sh"
    exit 1
fi

ssh-keygen -t rsa -f /etc/ssh/ssh_host_rsa_key -N ""
echo "[OK] RSA key generated"

ssh-keygen -t dsa -f /etc/ssh/ssh_host_dsa_key -N ""
echo "[OK] DSA key generated"

ssh-keygen -t ecdsa -f /etc/ssh/ssh_host_ecdsa_key -N ""
echo "[OK] ECDSA key generated"

echo "=== Restarting SSH service ==="
service ssh restart

echo "=== Done! SSH should now accept connections ==="
echo "Test from your PC with:"
echo "  ssh robotis@$(hostname -I | awk '{print $1}')"
