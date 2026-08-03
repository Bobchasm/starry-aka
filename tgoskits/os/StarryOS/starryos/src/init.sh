#!/bin/sh

export HOME=/root
export USER=root
export HOSTNAME=starry
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

printf "Welcome to \033[96m\033[1mStarry OS\033[0m!\n"
env
echo

printf "Use \033[1m\033[3mapk\033[0m to install packages.\n"
echo

# Do your initialization here!

cd "$HOME" || cd /
export PS1='${USER}@${HOSTNAME}:\w # '
STARRY_BASHRC="${HOME}/.starry_bashrc"
cat >"$STARRY_BASHRC" <<'EOF'
alias reboot='/sbin/reboot -f'
EOF
# Use a clean interactive shell. The shared Ubuntu rootfs may contain login
# scripts that assume fuller Linux syscall coverage than StarryOS has today.
exec /bin/bash --noprofile --rcfile "$STARRY_BASHRC" -i
