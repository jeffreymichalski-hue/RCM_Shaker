#!/usr/bin/env bash
# rcm_shaker_startup.sh - run from ~/.bashrc on the Thor.
#
#   1. Once per boot: put the NVMe drive first in the UEFI boot order, take the network boot entries
#      (PXE / HTTP) out of the order, and set the NVMe drive as the device for the next boot.
#   2. Once per boot: get remote desktop (RDP) ready - the sharing service started, RDP enabled, remote control allowed -
#      and write to the log whether it is listening and whether its user name and password can be read.
#   3. Start A2 RCM Shaker, if this is the Thor's own desktop (not ssh) and the tool is not running.
#
# Options:
#   --dry-run     show what would be done; change nothing and start nothing
#   --no-launch   do the boot order and remote desktop steps only
#   --no-rdp      leave remote desktop alone
#   --force       do the boot order step again even if it already ran this boot
#
# Log: ~/rcm_shaker_startup.log
# It never deletes a boot entry. It only changes the order (efibootmgr -o) and BootNext (efibootmgr -n).

APP_DIR="${RCM_SHAKER_DIR:-$HOME/a2_rcm_shaker}"
LOG="$HOME/rcm_shaker_startup.log"
FLAG="${XDG_RUNTIME_DIR:-/tmp}/rcm_shaker_boot_order_done"     # /run/user/<uid> is emptied at every boot

RDP_FLAG="${XDG_RUNTIME_DIR:-/tmp}/rcm_shaker_rdp_done"
DRY=0; LAUNCH=1; FORCE=0; RDP=1
for a in "$@"; do
    case "$a" in
        --dry-run) DRY=1 ;;
        --no-launch) LAUNCH=0 ;;
        --force) FORCE=1 ;;
        --no-rdp) RDP=0 ;;
    esac
done

say() { echo "rcm_shaker_startup: $*"; echo "$(date '+%Y-%m-%d %H:%M:%S') $*" >> "$LOG"; }

# Reads the text of "efibootmgr -v" on stdin. Prints three lines:
#   CUR=<current BootOrder>   NEW=<order to set, empty when no NVMe entry is found>   NVME=<first NVMe entry>
plan_order() {
    awk '
        /^BootOrder:/ { cur = $2 }
        /^Boot[0-9A-Fa-f][0-9A-Fa-f][0-9A-Fa-f][0-9A-Fa-f]/ {
            id = substr($0, 5, 4); low = tolower($0)
            if (low ~ /nvme/) kind[id] = "nvme"
            else if (low ~ /pxe|http|ipv4|ipv6|mac\(|network/) kind[id] = "net"
            else kind[id] = "other"
        }
        END {
            n = split(cur, o, ","); new = ""; first = ""
            for (i = 1; i <= n; i++) if (kind[o[i]] == "nvme") { new = new (new == "" ? "" : ",") o[i]; if (first == "") first = o[i]; seen[o[i]] = 1 }
            for (id in kind) if (kind[id] == "nvme" && !(id in seen)) { new = new (new == "" ? "" : ",") id; if (first == "") first = id }
            if (first != "") for (i = 1; i <= n; i++) if (kind[o[i]] != "nvme" && kind[o[i]] != "net") new = new "," o[i]
            print "CUR=" cur; print "NEW=" (first == "" ? "" : new); print "NVME=" first
        }'
}

boot_order_step() {
    if [ "$FORCE" = 0 ] && [ "$DRY" = 0 ] && [ -e "$FLAG" ]; then return 0; fi
    if ! command -v efibootmgr >/dev/null 2>&1; then say "boot order: efibootmgr is not installed (sudo apt install efibootmgr); skipped"; return 0; fi
    local listing plan CUR NEW NVME
    listing="$(efibootmgr -v 2>/dev/null)" || listing="$(sudo -n efibootmgr -v 2>/dev/null)"
    if [ -z "$listing" ]; then say "boot order: could not read the boot entries; skipped"; return 0; fi
    plan="$(printf '%s\n' "$listing" | plan_order)"
    CUR="$(printf '%s\n' "$plan" | sed -n 's/^CUR=//p')"
    NEW="$(printf '%s\n' "$plan" | sed -n 's/^NEW=//p')"
    NVME="$(printf '%s\n' "$plan" | sed -n 's/^NVME=//p')"
    if [ -z "$NVME" ]; then say "boot order: no NVMe boot entry found; nothing changed (order is $CUR)"; return 0; fi
    if [ "$DRY" = 1 ]; then
        say "dry run: boot order is $CUR; would set $NEW and next boot = Boot$NVME"
        return 0
    fi
    local SUDO="sudo -n"
    if ! sudo -n true 2>/dev/null; then
        if [ -t 0 ]; then say "boot order: needs your password once per boot"; SUDO="sudo"
        else say "boot order: sudo needs a password and this is not a terminal; skipped"; return 0; fi
    fi
    if [ "$CUR" = "$NEW" ]; then
        say "boot order: already $CUR (NVMe first, no network boot)"
    elif $SUDO efibootmgr -o "$NEW" >/dev/null 2>>"$LOG"; then
        say "boot order: was $CUR, set to $NEW"
    else
        say "boot order: FAILED to set $NEW (was $CUR)"; return 0
    fi
    if $SUDO efibootmgr -n "$NVME" >/dev/null 2>>"$LOG"; then say "next boot: Boot$NVME (NVMe)"; else say "next boot: FAILED to set Boot$NVME"; fi
    : > "$FLAG"
}

# Remote desktop: the Thor shares the logged-in desktop over RDP (gnome-remote-desktop, port 3389). The user name and password
# are set once with "grdctl rdp set-credentials" or in Settings; they live in the login keyring. With automatic login that
# keyring stays locked unless its password is empty, and then nobody can connect: the log says so.
rdp_step() {
    [ "$RDP" = 1 ] || return 0
    if [ "$FORCE" = 0 ] && [ "$DRY" = 0 ] && [ -e "$RDP_FLAG" ]; then return 0; fi
    if ! command -v grdctl >/dev/null 2>&1; then say "remote desktop: grdctl is not installed; skipped"; return 0; fi
    export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
    export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=$XDG_RUNTIME_DIR/bus}"
    if [ "$DRY" = 1 ]; then say "dry run: would enable RDP, allow remote control and start gnome-remote-desktop.service"; return 0; fi
    timeout 10 grdctl rdp enable >/dev/null 2>>"$LOG"
    timeout 10 grdctl rdp disable-view-only >/dev/null 2>>"$LOG"
    systemctl --user start gnome-remote-desktop.service >/dev/null 2>>"$LOG"
    sleep 2
    local st unit creds listen
    st="$(timeout 10 grdctl status 2>/dev/null)"
    unit="$(printf '%s\n' "$st" | sed -n 's/^[[:space:]]*Unit status:[[:space:]]*//p' | head -n 1)"
    if printf '%s\n' "$st" | grep -q "Username: (hidden)" && printf '%s\n' "$st" | grep -q "Password: (hidden)"; then creds="user name and password set"
    elif [ -z "$st" ]; then creds="status did not answer in 10 s - the login keyring is probably locked"
    else creds="user name or password NOT readable - set them, or the login keyring is locked"; fi
    if ss -ltn 2>/dev/null | grep -q ":3389[[:space:]]"; then listen="listening on port 3389"; else listen="NOT listening on port 3389"; fi
    say "remote desktop: service ${unit:-unknown}, $listen, $creds"
    : > "$RDP_FLAG"
}

launch_step() {
    [ "$LAUNCH" = 1 ] || return 0
    if [ -n "$SSH_CONNECTION" ] || [ -z "$DISPLAY" ]; then return 0; fi          # only on the Thor's own desktop
    if pgrep -f "run_a2_rcm_shaker.py" >/dev/null 2>&1; then return 0; fi        # already running
    if [ ! -f "$APP_DIR/run_a2_rcm_shaker.py" ]; then say "launch: $APP_DIR/run_a2_rcm_shaker.py not found; not started"; return 0; fi
    if [ "$DRY" = 1 ]; then say "dry run: would start A2 RCM Shaker from $APP_DIR"; return 0; fi
    (
        cd "$APP_DIR" || exit 0
        if [ -f venv/bin/activate ]; then . venv/bin/activate; elif [ -f .venv/bin/activate ]; then . .venv/bin/activate; fi
        setsid nohup python3 run_a2_rcm_shaker.py >> "$HOME/rcm_shaker_app.log" 2>&1 &
    )
    say "launch: A2 RCM Shaker started from $APP_DIR (output in ~/rcm_shaker_app.log)"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    boot_order_step
    launch_step
    rdp_step
fi
