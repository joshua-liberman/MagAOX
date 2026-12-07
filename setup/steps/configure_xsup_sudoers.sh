#!/bin/bash
# \file configure_xsup_sudoers.sh
# \brief Let members of the instrument dev group run commands as xsup without a password.
#
# xctrl and resuctrl start, stop and restart apps (including Python apps such as hamCtrl)
# with `sudo -u xsup`. Without this rule sudo prompts for a password every time. This is
# the rule the upstream MagAO-X provisioning installs (setup/steps/configure_xsup_aliases.sh,
# now in https://github.com/magao-x/magao-x-setup/). It grants passwordless sudo to the
# xsup user only, not to root.
#
# Run once per host, as a user with sudo rights:  bash setup/steps/configure_xsup_sudoers.sh
# Users must be in the instrument dev group (magaox-dev):  sudo usermod -aG magaox-dev <user>
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
source $DIR/../_common.sh
set -euo pipefail

if [[ "$instrument_user" == root ]]; then
  log_info "Instrument user is root (MAGAOX_ROLE=$MAGAOX_ROLE); no xsup sudoers rule needed"
  exit 0
fi

if ! getent group "$instrument_dev_group" > /dev/null; then
  exit_with_error "Group $instrument_dev_group does not exist; create it before running this step"
fi

tmpfile=$(mktemp)
trap 'rm -f "$tmpfile"' EXIT
cat <<HERE > "$tmpfile"
Defaults>$instrument_user !env_reset
Defaults>$instrument_user !secure_path
%$instrument_dev_group ALL = ($instrument_user) NOPASSWD: ALL
HERE

sudo visudo -cf "$tmpfile" || exit_with_error "visudo syntax check failed on $tmpfile"
sudo install -m 0440 -o root -g root "$tmpfile" /etc/sudoers.d/$instrument_user
log_success "Installed /etc/sudoers.d/$instrument_user: %$instrument_dev_group may run commands as $instrument_user without a password"

if ! id -nG "${SUDO_USER:-$USER}" | tr ' ' '\n' | grep -qx "$instrument_dev_group"; then
  log_warn "${SUDO_USER:-$USER} is not in $instrument_dev_group: run 'sudo usermod -aG $instrument_dev_group ${SUDO_USER:-$USER}' and log in again"
fi
