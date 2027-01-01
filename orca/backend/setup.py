'''
The setup checklist on each machine card: one-time setup the machine needs
(lingering, sudoers rules for CAN and the VM, the sharing helper, USB
Ethernet power saving...). The agent checks each item without sudo; a fix is
a short script, shown as it runs in a terminal on that machine, where sudo can
ask for the password. Nothing here types or stores passwords.
'''

from __future__ import annotations

import glob
import os
import re
import shlex
import time

from .runs import PlanError


SCRIPT_REMOTE_PATH = '~/.orca/setup-%s.sh'
# lance's constant for the robot's address on the lidar cable (the lidar
# sends its scans there); the same in both robot modes, despite its name
LIDAR_ADDRESS_CONSTANT = 'ip.net2.mac_vm_eth'
SAFE_PATH = re.compile(r'^~?[A-Za-z0-9_./-]*$')
CSM_VM_NEW_NAME = 'run-vm.sh.orca-new'
CSM_VM_NEW_LIBRARY = 'run-vm.lib-%s.orca-new'  # lib/<name>, uploaded
# The files run-vm.sh sources: source "$SCRIPTPATH/lib/common.sh"
RUN_VM_LIBRARY = re.compile(r'^\s*source "\$SCRIPTPATH/(lib/[\w.-]+\.sh)"',
                            re.M)

SCRIPT_START = '''#!/bin/bash
# Written by Orca: %s
set -e
echo "%s"
echo
PS4='$ '
set -x
'''
SCRIPT_END = '''
{ set +x; } 2>/dev/null
echo
echo "Done. Close this terminal; the checklist updates by itself."
'''

FIXES = {
    'linger': (
        'Keep processes running after SSH sessions end',
        'sudo loginctl enable-linger "$(id -un)"\n'),
    'rsync': (
        'Install rsync (for deploying code)',
        'if [ "$(uname)" = Darwin ]; then\n'
        '  /opt/homebrew/bin/brew install rsync\n'
        'else\n'
        '  sudo apt-get install -y rsync\n'
        'fi\n'),
    'avahi': (
        'Answer to <hostname>.local (mDNS)',
        'sudo apt-get install -y avahi-daemon\n'
        'sudo systemctl enable --now avahi-daemon\n'),
    'eee': (
        'Keep Energy Efficient Ethernet off on Realtek USB adapters',
        "sudo tee /etc/udev/rules.d/70-orca-eee.rules >/dev/null "
        "<<'RULE'\n"
        '# Written by Orca: RTL8153/8156 USB Ethernet adapters '
        'drop packets with Energy Efficient Ethernet on.\n'
        'ACTION=="add", SUBSYSTEM=="net", DRIVERS=="r8152", '
        'RUN+="/usr/sbin/ethtool --set-eee $name eee off"\n'
        'RULE\n'
        'sudo udevadm control --reload\n'
        'for driver in /sys/class/net/*/device/driver; do\n'
        '  name=$(echo "$driver" | cut -d/ -f5)\n'
        '  if [ "$(basename "$(readlink -f "$driver")")" = r8152 ]; then\n'
        '    sudo ethtool --set-eee "$name" eee off || true\n'
        '  fi\n'
        'done\n'),
    'can-sudo': (
        'Let run.sh --canbus bring up CAN without a password',
        'RULE="$(mktemp)"\n'
        'echo "$(id -un) ALL=(root) NOPASSWD: /usr/bin/slcand, '
        '/usr/bin/ip link *, /usr/sbin/ip link *, /usr/bin/pkill slcand" '
        '> "$RULE"\n'
        'sudo visudo -cf "$RULE"\n'
        'sudo install -o root -g root -m 0440 "$RULE" '
        '/etc/sudoers.d/csm-can\n'
        'rm -f "$RULE"\n'),
    'vm-sudo': (
        'Let run-vm.sh start the VM without a password',
        'RULE="$(mktemp)"\n'
        'echo "$(id -un) ALL=(root) NOPASSWD: '
        '/opt/homebrew/bin/qemu-system-aarch64, /opt/homebrew/bin/socat, '
        '/bin/kill, /opt/homebrew/bin/qemu-img" > "$RULE"\n'
        'sudo visudo -cf "$RULE"\n'
        'sudo install -o root -g wheel -m 0440 "$RULE" '
        '/etc/sudoers.d/csm-vm\n'
        'rm -f "$RULE"\n'),
    'reboot-sudo': (
        'Let Orca restart and shut down this machine without a password',
        'if [ "$(uname)" = Darwin ]; then\n'
        '  COMMAND="/sbin/shutdown -r now, /sbin/shutdown -h now"\n'
        '  GROUP=wheel\n'
        'else\n'
        '  SYSTEMCTL="$(command -v systemctl)"\n'
        '  COMMAND="$SYSTEMCTL reboot, $SYSTEMCTL poweroff"; GROUP=root\n'
        'fi\n'
        'RULE="$(mktemp)"\n'
        'echo "$(id -un) ALL=(root) NOPASSWD: $COMMAND" > "$RULE"\n'
        'sudo visudo -cf "$RULE"\n'
        'sudo install -o root -g "$GROUP" -m 0440 "$RULE" '
        '/etc/sudoers.d/orca-reboot\n'
        'rm -f "$RULE"\n'),
    'vm-tools': (
        'Install QEMU and socat with Homebrew',
        '/opt/homebrew/bin/brew install qemu socat\n'),
    'power-sudo': (
        'Let Orca read the power draw and switch low power mode without a '
        'password',
        'RULE="$(mktemp)"\n'
        'echo "$(id -un) ALL=(root) NOPASSWD: /usr/bin/powermetrics, '
        '/usr/bin/pmset -a lowpowermode 0, /usr/bin/pmset -a lowpowermode 1" '
        '> "$RULE"\n'
        'sudo visudo -cf "$RULE"\n'
        'sudo install -o root -g wheel -m 0440 "$RULE" '
        '/etc/sudoers.d/orca-power\n'
        'rm -f "$RULE"\n'),
}
# The Phoenix container on a native mac robot: phoenix-container.sh in the
# workspace does the work (it knows the pinned container version and what the
# image is built from).
CONTAINER_SCRIPT = '"$WORKSPACE/src/phoenix-driver/container/' \
    'phoenix-container.sh"'
# Fixes that need the machine's workspace path ($WORKSPACE in the script).
WORKSPACE_FIXES = {
    'container-tool': (
        'Install Apple container (the Phoenix container\'s runtime)',
        'bash %s install\n' % CONTAINER_SCRIPT),
    'container-config': (
        'Turn Rosetta off for container builds',
        'bash %s configure\n' % CONTAINER_SCRIPT),
    'can-kernel': (
        'Build the CAN kernel for the Phoenix container (about 5 minutes)',
        'bash %s kernel\n' % CONTAINER_SCRIPT),
    'phoenix-image': (
        'Build the Phoenix driver image and the driver for it (about 5 '
        'minutes)',
        'bash %s image\n'
        'bash %s build\n' % (CONTAINER_SCRIPT, CONTAINER_SCRIPT)),
    'pixi': (
        'Set up ROS (pixi environment) for the native workspace',
        'cd "$WORKSPACE"\n'
        'PIXI="$(command -v pixi || echo "$HOME/.pixi/bin/pixi")"\n'
        'if [ ! -x "$PIXI" ]; then\n'
        '  curl -fsSL https://pixi.sh/install.sh | bash\n'
        '  PIXI="$HOME/.pixi/bin/pixi"\n'
        'fi\n'
        'cp src/project/pixi/pixi.toml pixi.toml\n'
        '[ -f src/project/pixi/pixi.lock ] && cp src/project/pixi/pixi.lock '
        'pixi.lock\n'
        '"$PIXI" install\n'),
    'ros-firewall': (
        'Let the ROS programs through the macOS firewall, now and after '
        'every build',
        # 1. a sudoers rule: socketfilterfw --add / --unblockapp for paths in
        #    this workspace only, so build.sh can allow programs a build adds
        'FIREWALL=/usr/libexec/ApplicationFirewall/socketfilterfw\n'
        'REAL_WORKSPACE="$(cd "$WORKSPACE" && pwd -P)"\n'
        'RULE="$(mktemp)"\n'
        # (--remove clears stale entries; it only makes the firewall
        # stricter)
        'echo "$(id -un) ALL=(root) NOPASSWD: $FIREWALL --add '
        '$REAL_WORKSPACE/*, $FIREWALL --unblockapp $REAL_WORKSPACE/*, '
        '$FIREWALL --remove *" > "$RULE"\n'
        'sudo visudo -cf "$RULE"\n'
        'sudo install -o root -g wheel -m 0440 "$RULE" '
        '/etc/sudoers.d/orca-firewall\n'
        'rm -f "$RULE"\n'
        # 2. allow what is built now (the same script build.sh runs)
        'bash "$WORKSPACE/src/project/pixi/allow_firewall.sh" "$WORKSPACE"\n'),
}
# Fixes that need the lidar's address ($ADDRESS in the script). The adapter is
# the plugged-in USB Ethernet adapter ("USB ... LAN" hardware port) or, with
# more than one, the one with a link (the lidar connected).
ADDRESS_FIXES = {
    'lidar-adapter': (
        'Give the lidar\'s USB Ethernet adapter its address',
        # USB Ethernet services ("USB 10/100/1000 LAN", "... LAN 2") whose
        # adapter is plugged in, and of those, the ones with a link
        'present=(); linked=()\n'
        'while IFS="|" read -r service device; do\n'
        '  ifconfig "$device" >/dev/null 2>&1 || continue\n'
        '  present+=("$service")\n'
        '  ifconfig "$device" | grep -q "status: active" '
        '&& linked+=("$service")\n'
        'done < <(networksetup -listnetworkserviceorder | awk \'\n'
        '  /^\\([0-9*]+\\) / { service = $0; sub(/^\\([0-9*]+\\) /, "", '
        'service) }\n'
        '  /^\\(Hardware Port: / && /USB|LAN/ && !/Thunderbolt/ {\n'
        '    device = $0; sub(/.*Device: /, "", device); sub(/\\)$/, "", '
        'device)\n'
        '    print service "|" device }\')\n'
        'if [ "${#linked[@]}" -eq 1 ]; then service="${linked[0]}"\n'
        'elif [ "${#present[@]}" -eq 1 ]; then service="${present[0]}"\n'
        'else\n'
        '  { set +x; } 2>/dev/null\n'
        '  echo "Can\'t tell which USB Ethernet adapter is the lidar\'s '
        '(plugged in: ${present[*]:-none})."\n'
        '  echo "Plug in the lidar\'s adapter and connect the lidar, then run '
        'this again."\n'
        '  exit 1\n'
        'fi\n'
        'sudo networksetup -setmanual "$service" "$ADDRESS" 255.255.255.0\n'
        'networksetup -getinfo "$service"\n'),
}
# Fixed elsewhere in the app.
LINK_FIXES = {'workspace': ('Deploy', '#/deploy')}

# The checklist in groups, one per thing the machine is set up for, in the
# order shown: (id, title, what it's for, check ids in the order their fixes
# run). A check the agent reports that isn't listed goes in the last group.
GROUPS = [
    ('manage', 'Orca control',
     'Restart and shut down from the card, power readings and low power '
     'mode, and processes that keep running after SSH sessions end.',
     ['reboot-sudo', 'linger', 'power-sudo']),
    ('build', 'Build and run code',
     'Deploying, building and running the workspace.',
     ['ros', 'pixi', 'rsync', 'ros-firewall', 'workspace']),
    ('robot', 'Robot hardware',
     'The motors over CAN and the lidar\'s network link.',
     ['can-sudo', 'container-tool', 'container-config', 'can-kernel',
      'phoenix-image', 'lidar-adapter']),
    ('vm', 'Robot VM',
     'Running the robot in the csm-vm virtual machine on this mac.',
     ['csm-vm', 'vm-tools', 'vm-sudo']),
    ('network', 'Network',
     'Its .local name, USB Ethernet adapters and sharing internet over '
     'Ethernet.',
     ['avahi', 'eee', 'sharing']),
]
# Between a group script's steps
STEP_START = '''
{ set +x; } 2>/dev/null
echo
echo "== %s =="
set -x
'''


def scriptFor(check_id: str, title: str, body: str) -> str:
    return SCRIPT_START % (check_id, title) + body + SCRIPT_END


def groupScript(group_id: str, title: str, steps: list) -> str:
    '''One script for a group's fixes, [(title, body)] in order: each runs
    in a subshell (its cd and variables stay its own), and the first that
    fails stops the rest.'''
    script = SCRIPT_START % (group_id, title)
    for step_title, body in steps:
        script += (STEP_START % step_title.replace('"', "'")
                   + '(\n' + body + ')\n')
    return script + SCRIPT_END


def groupChecks(checks: list) -> list:
    '''The checks in GROUPS' groups: [{id, title, detail, state,
    check_ids}], only groups that have a check, each in the worst state of
    its checks.'''
    by_id = {check['id']: check for check in checks}
    listed = {check_id for _, _, _, ids in GROUPS for check_id in ids}
    groups = []
    for index, (group_id, title, detail, ids) in enumerate(GROUPS):
        members = [check_id for check_id in ids if check_id in by_id]
        if index == len(GROUPS) - 1:
            members += [check['id'] for check in checks
                        if check['id'] not in listed]
        if not members:
            continue
        states = {by_id[check_id]['state'] for check_id in members}
        state = ('todo' if 'todo' in states else
                 'optional' if 'optional' in states else 'ok')
        fixable = [check_id for check_id in members
                   if by_id[check_id]['state'] != 'ok'
                   and (by_id[check_id].get('fix') or {}).get('kind')
                   == 'terminal']
        groups.append({'id': group_id, 'title': title, 'detail': detail,
                       'state': state, 'check_ids': members,
                       'fix': {'kind': 'terminal', 'check_ids': fixable}
                       if fixable else None})
    return groups


def localRunVm() -> str:
    '''This laptop's up-to-date run-vm.sh (from its csm-vm checkout), or
    None.'''
    home = os.path.expanduser('~')
    patterns = ('code/csm-vm/run-vm.sh', '*/run-vm.sh', '*/*/run-vm.sh')
    for pattern in patterns:
        for path in sorted(glob.glob(os.path.join(home, pattern))):
            with open(path) as file:
                text = file.read()
            if '--overlay' in text and 'SERIAL_SOCKET' in text:
                return path
    return None


class Setup:

    def __init__(self, orca):
        self.orca = orca

    async def refresh(self, link):
        machine = link.machine
        result = await link.call('setup.check', {
            'workspace': machine.workspace,
            'csm_vm_path': machine.vm.csm_vm_path if machine.vm else None,
            'tags': machine.setup,
            'is_local': machine.is_local,
            'share_helper_hash': self.orca.sharing.helper_hash,
            'lidar_address': self.lidarAddress(),
        }, timeout_s=60)
        for check in result['checks']:
            check['fix'] = self.fixFor(check['id'])
        link.state['setup'] = {'checks': result['checks'],
                               'groups': groupChecks(result['checks']),
                               'checked_s': time.time()}
        link.publish()

    def lidarAddress(self):
        config = self.orca.lanceConfig()
        try:
            value = config.constant(LIDAR_ADDRESS_CONSTANT) if config else None
        except Exception:  # the files don't load: no check then
            return None
        return value if isinstance(value, str) else None

    def fixFor(self, check_id: str):
        if check_id in FIXES or check_id in WORKSPACE_FIXES \
                or check_id in ADDRESS_FIXES or check_id == 'sharing':
            return {'kind': 'terminal'}
        if check_id == 'csm-vm':
            return {'kind': 'terminal'} if localRunVm() else None
        if check_id in LINK_FIXES:
            label, href = LINK_FIXES[check_id]
            return {'kind': 'link', 'label': label, 'href': href}
        return None

    async def fixCommand(self, link, check_id: str) -> list:
        '''Write the fix script to the machine; returns the command to run
        it in a terminal there.'''
        if check_id == 'sharing':
            return await self.orca.sharing.installCommand(
                link.machine.id)
        title, body = await self.fixStep(link, check_id)
        written = await link.call('file.write', {
            'path': SCRIPT_REMOTE_PATH % check_id,
            'content': scriptFor(check_id, title, body)})
        return ['/bin/bash', written['path']]

    async def groupFixCommand(self, link, group_id: str) -> list:
        '''Write one script running the fixes of a group's checks that
        aren't done, in order; returns the command to run it in a terminal
        there (one terminal, so sudo asks for the password once).'''
        setup = link.state.get('setup') or {}
        group = next((group for group in setup.get('groups') or []
                      if group['id'] == group_id), None)
        if group is None or not group.get('fix'):
            raise PlanError('nothing to set up in "%s" on %s'
                            % (group_id, link.machine.label))
        steps = []
        for check_id in group['fix']['check_ids']:
            if check_id == 'sharing':
                command = await self.orca.sharing.installCommand(
                    link.machine.id)
                steps.append(('Install the internet sharing helper',
                              ' '.join(shlex.quote(part) for part in command)
                              + '\n'))
            else:
                steps.append(await self.fixStep(link, check_id))
        written = await link.call('file.write', {
            'path': SCRIPT_REMOTE_PATH % group_id,
            'content': groupScript(group_id, group['title'], steps)})
        return ['/bin/bash', written['path']]

    async def fixStep(self, link, check_id: str) -> tuple:
        '''(title, script body) of one check's fix.'''
        if check_id == 'csm-vm':
            title, body = await self.pushRunVm(link)
        elif check_id in FIXES:
            title, body = FIXES[check_id]
        elif check_id in WORKSPACE_FIXES:
            workspace = link.machine.workspace
            if not workspace or not SAFE_PATH.match(workspace):
                raise PlanError('%s has no usable workspace path'
                                % link.machine.label)
            title, body = WORKSPACE_FIXES[check_id]
            shell_path = ('"$HOME"/' + workspace[2:]
                          if workspace.startswith('~/') else '"%s"' % workspace)
            body = 'WORKSPACE=%s\n' % shell_path + body
        elif check_id in ADDRESS_FIXES:
            address = self.lidarAddress()
            if not address or not re.match(r'^[0-9.]+$', address):
                raise PlanError('no lidar address in lance\'s config (%s)'
                                % LIDAR_ADDRESS_CONSTANT)
            title, body = ADDRESS_FIXES[check_id]
            body = 'ADDRESS=%s\n' % address + body
        else:
            raise PlanError('nothing to run for "%s"' % check_id)
        return title, body

    async def pushRunVm(self, link) -> tuple:
        '''Copy this laptop's run-vm.sh, and the lib/ files it sources, next
        to the machine's and swap them in (the old ones are kept as
        run-vm.sh.bak and lib.bak).'''
        source = localRunVm()
        if source is None or not link.machine.vm:
            raise PlanError('no up-to-date csm-vm checkout on this laptop')
        folder = link.machine.vm.csm_vm_path
        if not SAFE_PATH.match(folder):
            raise PlanError('unusual csm-vm path: ' + folder)
        libraries = sorted(glob.glob(os.path.join(
            os.path.dirname(source), 'lib', '*.sh')))
        with open(source) as file:
            needed = set(RUN_VM_LIBRARY.findall(file.read()))
        missing = needed - {'lib/' + os.path.basename(path)
                            for path in libraries}
        if missing:
            raise PlanError('the csm-vm checkout on this laptop is missing '
                            + ', '.join(sorted(missing)))
        uploads = [(source, CSM_VM_NEW_NAME)] + [
            (path, CSM_VM_NEW_LIBRARY % os.path.basename(path))
            for path in libraries]
        for path, name in uploads:
            with open(path) as file:
                await link.call('file.write', {
                    'path': folder.rstrip('/') + '/' + name,
                    'content': file.read()})
        shell_folder = '"$HOME"/' + folder[2:] if folder.startswith('~/') \
            else '"%s"' % folder
        body = 'cd %s\n' % shell_folder
        if libraries:
            body += ('rm -rf lib.bak\n'
                     '[ -d lib ] && cp -Rp lib lib.bak\n'
                     'mkdir -p lib\n')
            for path in libraries:
                name = os.path.basename(path)
                body += 'mv %s lib/%s\n' % (CSM_VM_NEW_LIBRARY % name, name)
        body += ('cp -p run-vm.sh run-vm.sh.bak\n'
                 'mv %s run-vm.sh\n'
                 'chmod +x run-vm.sh\n'
                 './run-vm.sh --help | grep -e --overlay\n'
                 % CSM_VM_NEW_NAME)
        return ('Update run-vm.sh from %s' % source.replace(
            os.path.expanduser('~'), '~'), body)
