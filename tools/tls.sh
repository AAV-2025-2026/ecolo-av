#!/usr/bin/env bash
# The team's HTTPS certificate, for aav_web --tls-cert: browsers give a page WebGPU (the
# views' pretty sky) only over HTTPS or on localhost
# (docs/designs/2026-12-05_screens-in-the-browser.md, section 2). mkcert comes from pixi's
# webviews environment.
#
#   pixi run tls                      # make the certificate (on ONE laptop, once)
#   pixi run tls --ip 192.168.1.50    # ... also for the Orin's address
#   pixi run tls --install            # trust the team root on this Mac (asks for its password)
#   pixi run tls --to-orin [HOST]     # copy the certificate to the Orin (aav-orin)
#   pixi run tls --show               # what is here, and for which names
#
# What goes where (never in git, logs or docs):
#
#   ~/.config/aav/tls/aav.pem, aav-key.pem   the certificate and its key: the Orin, and
#                                            each laptop that serves (aav_web --tls-cert)
#   ~/.config/aav/tls/rootCA.pem             the team root (public): every MacBook trusts
#                                            it (--install; Safari and Chrome read the
#                                            Mac's keychain; Firefox its own store)
#   mkcert's own folder (mkcert -CAROOT)     the root's KEY: on the laptop that made it,
#                                            never copied
#
# Another MacBook: copy rootCA.pem (only that file) into its ~/.config/aav/tls/, then
# pixi run tls --install there.
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail

dir=${AAV_TLS_DIR:-$HOME/.config/aav/tls}
names="aav-orin aav-orin.local localhost 127.0.0.1 ::1"
action=make host=aav-orin
while [ $# -gt 0 ]; do
  case "$1" in
    --ip)
      [ $# -gt 1 ] || { echo "tls: --ip ADDRESS" >&2; exit 2; }
      names="$names $2"; shift ;;
    --install) action=install ;;
    --show) action=show ;;
    --to-orin)
      action=to-orin
      if [ $# -gt 1 ] && [ "${2#-}" = "$2" ]; then host=$2; shift; fi ;;
    -h|--help) sed -n '2,27p' "$0"; exit 0 ;;
    *) echo "tls: unknown option $1 (--ip ADDRESS, --install, --to-orin [HOST], --show)" >&2; exit 2 ;;
  esac
  shift
done

if ! command -v mkcert > /dev/null; then
  echo "tls: no mkcert here: run it through pixi (pixi run tls), which installs it" >&2
  exit 1
fi

case $action in
  make)
    # This computer's own name too, so its own aav_web is trusted by that name.
    own=$(hostname -s 2>/dev/null || hostname)
    names="$names $own $own.local"
    mkdir -p "$dir"
    chmod 700 "$dir"
    echo "tls: the team root lives in $(mkcert -CAROOT) (its key never leaves this laptop)"
    # shellcheck disable=SC2086
    mkcert -cert-file "$dir/aav.pem" -key-file "$dir/aav-key.pem" $names
    chmod 600 "$dir/aav-key.pem"
    cp "$(mkcert -CAROOT)/rootCA.pem" "$dir/rootCA.pem"
    echo "tls: made $dir/aav.pem and aav-key.pem for: $names"
    echo "tls: next: pixi run tls --install (this Mac trusts it), pixi run tls --to-orin"
    ;;
  install)
    [ -f "$dir/rootCA.pem" ] || { echo "tls: no $dir/rootCA.pem: copy the team's here first" >&2; exit 1; }
    # mkcert installs whatever root is in CAROOT; with only rootCA.pem there, it trusts it
    # and can't make certificates (as on every laptop but the one that made it).
    if [ -f "$(mkcert -CAROOT)/rootCA.pem" ] && cmp -s "$(mkcert -CAROOT)/rootCA.pem" "$dir/rootCA.pem"; then
      mkcert -install
    else
      CAROOT=$dir mkcert -install
    fi
    echo "tls: this computer trusts the team root: https://aav-orin:8781/ opens without a warning"
    ;;
  to-orin)
    for f in aav.pem aav-key.pem rootCA.pem; do
      [ -f "$dir/$f" ] || { echo "tls: no $dir/$f: pixi run tls makes it" >&2; exit 1; }
    done
    echo "tls: copying the certificate to $host:~/.config/aav/tls/"
    ssh "$host" 'mkdir -p ~/.config/aav/tls && chmod 700 ~/.config/aav/tls'
    scp -q "$dir/aav.pem" "$dir/aav-key.pem" "$dir/rootCA.pem" "$host":.config/aav/tls/
    ssh "$host" 'chmod 600 ~/.config/aav/tls/aav-key.pem'
    echo "tls: car.launch.py serves HTTPS on 8781 when both files are there (web_tls:=)"
    ;;
  show)
    for f in aav.pem aav-key.pem rootCA.pem; do
      if [ -f "$dir/$f" ]; then echo "tls: $dir/$f: here"; else echo "tls: $dir/$f: MISSING"; fi
    done
    if [ -f "$dir/aav.pem" ] && command -v openssl > /dev/null; then
      openssl x509 -in "$dir/aav.pem" -noout -enddate -ext subjectAltName 2>/dev/null || true
    fi
    ;;
esac
