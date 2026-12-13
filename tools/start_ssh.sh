#!/proc/boot/ksh

# 1. Stop noisy/conflicting background daemons
slay -f dumper 2>/dev/null

# 2. Bring up ASIX USB Ethernet on en0 (10.1.1.47/24)
TARGET="ifwatchd"
TIMEOUT=30
i=0
while [ -z "$(slay -p "$TARGET" 2>/dev/null)" ] && [ "$i" -lt "$TIMEOUT" ]; do
    sleep 1
    i=$((i + 1))
        echo "Waiting for $TARGET"
done
echo "Killing $TARGET"
slay -f -Q "$TARGET"

if ! ifconfig en0 >/dev/null 2>&1; then
    mount -Tio-pkt /proc/boot/devn-asix.so
fi
ifconfig en0 10.1.1.47/24 up

# 3. Locate dropbearmulti and install symlinks in /tmp
BIN_SRC=""
for candidate in /map/ssh/dropbearmulti /map/dropbearmulti /fs/U0/ssh/dropbearmulti /fs/U0/dropbearmulti; do
    if [ -s "$candidate" ]; then
        BIN_SRC="$candidate"
        break
    fi
done

if [ -z "$BIN_SRC" ]; then
    echo "ERROR: dropbearmulti not found on /map or /fs/U0"
    exit 1
fi

for app in dropbear dbclient dropbearkey scp ssh; do
    ln -sf "$BIN_SRC" "/tmp/$app"
done

# 4. Ensure /dev/urandom and PTY driver are running
/fs/sd0/random -p -t
sleep 5
pidin a | grep '[d]evc-pty' >/dev/null || /proc/boot/devc-pty &

# 5. Install authorized_keys into 0700 /tmp/root/.ssh for strict Dropbear checks
mkdir -p /tmp/root/.ssh
chmod 700 /tmp/root /tmp/root/.ssh
for keysrc in /map/ssh/authorized_keys /fs/U0/ssh/authorized_keys; do
    if [ -s "$keysrc" ]; then
                cp "$keysrc" /tmp/root/.ssh/authorized_keys
        chmod 600 /tmp/root/.ssh/authorized_keys
        break
    fi
done

# 6. Persist host key on /map/ssh so fingerprint never changes across reboots
if [ -f /map/ssh/dropbear_ed25519_host_key ]; then
    HOST_KEY="/map/ssh/dropbear_ed25519_host_key"
else
    HOST_KEY="/tmp/dropbear_ed25519_host_key"
fi
[ -s "$HOST_KEY" ] || /tmp/dropbearkey -t ed25519 -f "$HOST_KEY"

# 7. Presereve PATH
if [ ! -f /tmp/root/.profile ]; then
        if [ -f /map/ssh/.profile ]; then
                ln -sf /map/ssh/.profile /tmp/root/.profile
        else
                cat << 'EOF' > /map/ssh/.profile
export PATH=":/tmp:/proc/boot:/bin:/usr/bin:/usr/sbin:/sbin:/fs/sd0:/fs/sd0/cmd:/:/opt/bin"
EOF
                ln -sf /map/ssh/.profile /tmp/root/.profile
        fi
fi

# 8. Start Dropbear
# Start Dropbear in passwordless root mode (-B disables password)
# /tmp/dropbear -B -p 22 -r "$HOST_KEY"

# Start Dropbear in key-only mode (-s disables password auth, -g disables root password)
/tmp/dropbear -s -g -p 22 -r "$HOST_KEY"
