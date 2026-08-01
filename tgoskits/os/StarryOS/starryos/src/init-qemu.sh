#!/bin/sh

export HOME=/root
export USER=root
export HOSTNAME=starry
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PS1='${USER}@${HOSTNAME}:\w # '

cd "$HOME" || cd /
exec /bin/sh -i
