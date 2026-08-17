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

APP_ROOT=/home/orangepi/starry/app
APP_LOG=/tmp/tennis-autostart.log

if [ -z "${STARRY_SKIP_AUTO_TENNIS:-}" ] && [ -x "$APP_ROOT/tennis" ]; then
    echo "Auto-starting tennis once..."
    (
        cd "$APP_ROOT" || exit 1
        export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-$APP_ROOT/runtime_lib}"
        export TENNIS_PERF_MODE="${TENNIS_PERF_MODE:-aggressive}"
        export TENNIS_NPU_CORES="${TENNIS_NPU_CORES:-auto}"
        exec ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
    ) >"$APP_LOG" 2>&1 &
    echo "tennis log: $APP_LOG"
    echo
fi

cd "$HOME" || cd /
export PS1='${USER}@${HOSTNAME}:\w # '
STARRY_BASHRC="${HOME}/.starry_bashrc"
cat >"$STARRY_BASHRC" <<'EOF'
alias reboot='/sbin/reboot -f'
alias tennis-match='cd /home/orangepi/starry/app && env LD_LIBRARY_PATH="$PWD/runtime_lib" TENNIS_PERF_MODE=aggressive TENNIS_NPU_CORES=auto ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3'
EOF
# Use a clean interactive shell. The shared Ubuntu rootfs may contain login
# scripts that assume fuller Linux syscall coverage than StarryOS has today.
exec /bin/bash --noprofile --rcfile "$STARRY_BASHRC" -i
