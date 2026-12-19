#!/usr/bin/env bash
# rcm_shaker_rdp_setup.sh - set up remote desktop (RDP) on the Thor from a desktop icon.
#
# Run at the Thor's own screen (the "Remote Desktop Setup" icon opens it in a terminal). It asks for the RDP user name
# and password, stores them, turns desktop sharing on with remote control, starts the service and shows how to connect.
# If the Thor's login keyring is locked, a box appears on the screen asking for the login password: answer it.
#
# The password is typed at a hidden prompt. It is not written to the log or kept in the shell history.

LOG="$HOME/rcm_shaker_startup.log"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=$XDG_RUNTIME_DIR/bus}"

finish() { echo; read -r -p "Press Enter to close this window. " _; exit "${1:-0}"; }
note() { echo "$(date '+%Y-%m-%d %H:%M:%S') rdp setup: $*" >> "$LOG"; }

echo "=============================================="
echo "  A2 RCM Shaker - Remote Desktop Setup (Thor)"
echo "=============================================="
echo
if ! command -v grdctl >/dev/null 2>&1; then
    echo "grdctl is not installed on this machine, so remote desktop cannot be set up from here."
    note "grdctl not installed"; finish 1
fi

echo "This sets the user name and password that a laptop uses to open this Thor's screen over RDP."
echo "They are separate from the Linux login. Press Enter at the user name to keep the ones already set."
echo
read -r -p "RDP user name (Enter = keep the current one): " RUSER
if [ -n "$RUSER" ]; then
    while :; do
        read -r -s -p "RDP password: " P1; echo
        read -r -s -p "RDP password again: " P2; echo
        if [ -z "$P1" ]; then echo "The password cannot be empty. Try again."
        elif [ "$P1" != "$P2" ]; then echo "The two entries differ. Try again."
        else break; fi
    done
    echo
    echo "Storing the user name and password..."
    echo "(If a box on the screen asks for a password to unlock the keyring, enter the Linux login password.)"
    if grdctl rdp set-credentials "$RUSER" "$P1"; then note "user name and password stored for RDP user '$RUSER'"
    else echo "FAILED to store them."; note "set-credentials FAILED"; unset P1 P2; finish 1; fi
    unset P1 P2
else
    echo "Keeping the current user name and password."
    echo "(If a box on the screen asks for a password to unlock the keyring, enter the Linux login password.)"
    grdctl status --show-credentials >/dev/null 2>&1          # reading them makes the keyring ask to be unlocked
fi

echo "Turning desktop sharing on, with remote control..."
grdctl rdp enable && grdctl rdp disable-view-only
systemctl --user enable gnome-remote-desktop.service >/dev/null 2>&1
systemctl --user restart gnome-remote-desktop.service
sleep 2

echo
ST="$(timeout 10 grdctl status 2>/dev/null)"
UNIT="$(printf '%s\n' "$ST" | sed -n 's/^[[:space:]]*Unit status:[[:space:]]*//p' | head -n 1)"
OK=1
if [ "$UNIT" = "active" ]; then echo "  [ OK ] sharing service is running"; else echo "  [FAIL] sharing service is '${UNIT:-not answering}'"; OK=0; fi
if ss -ltn 2>/dev/null | grep -q ":3389[[:space:]]"; then echo "  [ OK ] listening on port 3389"; else echo "  [FAIL] not listening on port 3389"; OK=0; fi
if printf '%s\n' "$ST" | grep -q "Username: (hidden)" && printf '%s\n' "$ST" | grep -q "Password: (hidden)"; then echo "  [ OK ] user name and password are set"
else echo "  [FAIL] user name or password is not set or cannot be read"; OK=0; fi

echo
if [ "$OK" = 1 ]; then
    echo "REMOTE DESKTOP IS READY"
    note "ready: service active, port 3389, credentials set"
    echo
    echo "This Thor's addresses:"
    ip -4 -br addr 2>/dev/null | awk '$1 != "lo" && $3 != "" { printf "    %-16s %s\n", $1, $3 }'
    echo
    echo "From the laptop (use the Thor's address on the cable between them):"
    echo "    xfreerdp /v:10.42.0.55 /u:${RUSER:-<RDP user name>} /d: /cert:tofu /dynamic-resolution /clipboard"
else
    echo "REMOTE DESKTOP IS NOT READY - see the lines marked FAIL above."
    note "NOT ready (service '${UNIT:-?}')"
fi
finish $((1 - OK))
