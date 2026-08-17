"""provision_pi.py's own dry-run/fake-target suite — the tool's promise,
tested: diff-before-write, read-back verify, idempotence, command-phase
containment, calibration preservation. A provisioning script is exactly the
kind of code that only ever runs at the worst moment; this is its bench.
"""
import importlib.util
import os

import pytest


def _load_provision():
    d = os.path.dirname(os.path.abspath(__file__))
    for _ in range(6):
        cand = os.path.join(d, 'tools', 'provision_pi.py')
        if os.path.exists(cand):
            spec = importlib.util.spec_from_file_location('provision_pi', cand)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod
        d = os.path.dirname(d)
    raise FileNotFoundError('tools/provision_pi.py not found above test dir')


prov = _load_provision()


def run(tmp_path, *argv):
    return prov.main(['--target', str(tmp_path), *argv])


def test_dry_run_touches_nothing(tmp_path):
    assert run(tmp_path, '--dry-run') == 0
    assert list(tmp_path.iterdir()) == [], \
        '--dry-run wrote files — the flag is a lie'


def test_file_phases_lay_files_on_fake_target(tmp_path):
    assert run(tmp_path) == 0
    cfg = (tmp_path / 'boot/firmware/config.txt').read_text()
    for line in prov.BOOT_CONFIG_LINES:
        assert line in cfg
    assert (tmp_path / 'etc/default/zramswap').read_text() == prov.ZRAM_CONFIG
    units = os.listdir(tmp_path / 'etc/systemd/system')
    assert 'rasptank-safety.service' in units
    assert 'rasptank-bringup.service' in units


def test_installed_units_match_repo_sources(tmp_path):
    # Read-back-verify end to end: what landed is byte-identical to the repo.
    assert run(tmp_path) == 0
    src = os.path.join(prov.REPO_ROOT, 'rasptank_bringup', 'systemd')
    for name in os.listdir(src):
        assert (tmp_path / 'etc/systemd/system' / name).read_text() == \
            open(os.path.join(src, name)).read()


def test_second_run_is_idempotent(tmp_path, capsys):
    run(tmp_path)
    capsys.readouterr()
    assert run(tmp_path) == 0
    out = capsys.readouterr().out
    assert 'written+verified' not in out, 'second run must change nothing'
    assert 'unchanged' in out


def test_existing_config_lines_are_appended_not_clobbered(tmp_path):
    p = tmp_path / 'boot/firmware'
    p.mkdir(parents=True)
    (p / 'config.txt').write_text('# user tuning\ngpu_mem=16\n')
    run(tmp_path)
    cfg = (p / 'config.txt').read_text()
    assert cfg.startswith('# user tuning\ngpu_mem=16\n'), \
        'ensure_lines must never rewrite what the operator put there'
    for line in prov.BOOT_CONFIG_LINES:
        assert line in cfg


def test_cmdline_serial_console_stripped_others_kept(tmp_path):
    p = tmp_path / 'boot/firmware'
    p.mkdir(parents=True)
    (p / 'cmdline.txt').write_text(
        'console=serial0,115200 console=tty1 root=LABEL=writable ro\n')
    run(tmp_path)
    line = (p / 'cmdline.txt').read_text().strip()
    assert 'console=serial0,115200' not in line, \
        'a serial console would fight the C1 for the PL011 (UART is the lidar\'s)'
    assert 'console=tty1' in line and 'root=LABEL=writable' in line


def test_command_phases_never_execute_off_root(tmp_path, capsys):
    # The containment promise: on a fake target every apt/git/systemctl line
    # is printed and skipped. If this fails, running the suite just tried to
    # apt-install onto the dev machine.
    assert run(tmp_path) == 0
    out = capsys.readouterr().out
    assert 'SKIPPED' in out
    assert 'ran —' not in out
    assert not (tmp_path / 'home/rasptank/rasptank_ws').exists()


def test_flash_is_manual_and_gated(tmp_path, capsys):
    assert run(tmp_path, '--only', 'flash') == 0
    out = capsys.readouterr().out
    assert 'OI-06' in out and 'MANUAL' in out
    assert list(tmp_path.iterdir()) == []


def test_preserved_calibration_is_never_written(tmp_path, monkeypatch):
    cal = tmp_path / 'home/rasptank/calibration'
    cal.mkdir(parents=True)
    (cal / 'imu_bias.yaml').write_text('measured: do not touch\n')
    # Force a phase to try writing into the preserved tree.
    report = prov.Report()
    ctx = prov.Ctx(str(tmp_path), False, report)
    changed = prov.write_verified(
        ctx, 'home/rasptank/calibration/imu_bias.yaml', 'clobbered\n', 'test')
    assert not changed
    assert (cal / 'imu_bias.yaml').read_text() == 'measured: do not touch\n'
    assert any('PRESERVED' in a for _, a, _ in report.rows)


def test_src_clone_owner_and_branch_pin(tmp_path, capsys):
    # Day 0 runbook §0: the clone owner was the nonexistent 'alexander-gomez'
    # — the src phase would 404 on the Pi, discovered only at the bench.
    # The branch pin is the owner's 2026-08-17 decision (the Pi deploys the
    # rebuild branch until the merge to main lands).
    assert run(tmp_path, '--only', 'src') == 0
    out = capsys.readouterr().out
    assert 'alexander-gomez' not in out
    assert prov.REPO_URL == \
        'https://github.com/alexandergmzx/rasptank-ros2.git'
    assert f'--branch {prov.REPO_BRANCH} {prov.REPO_URL}' in out
    assert 'https://github.com/Slamtec/sllidar_ros2.git' in out


def test_build_has_memory_governor(tmp_path, capsys):
    # Day 0 runbook §0: default colcon parallelism compiling sllidar_ros2 on
    # 512 MB would very likely OOM even with zram. Both build paths (full
    # provision and --update) must carry the governor.
    assert run(tmp_path, '--only', 'build') == 0
    out = capsys.readouterr().out
    assert 'MAKEFLAGS=-j1' in out and '--executor sequential' in out
    capsys.readouterr()
    assert run(tmp_path, '--update') == 0
    out = capsys.readouterr().out
    assert 'MAKEFLAGS=-j1' in out and '--executor sequential' in out


def test_safety_unit_is_namespaced():
    # Audit finding B-01 (2026-08-09, resolved 2026-08-17): unnamespaced, the
    # deadman zeroes /cmd_vel while motor_bridge listens on /robot2/cmd_vel —
    # the safety function deploys disconnected and every liveness check still
    # passes. This pins the remap in the unit that provisioning installs.
    unit = os.path.join(prov.REPO_ROOT, 'rasptank_bringup', 'systemd',
                        'rasptank-safety.service')
    exec_lines = [l for l in open(unit) if l.startswith('ExecStart=')]
    assert len(exec_lines) == 1
    assert '-r __ns:=/robot2' in exec_lines[0]


def test_unknown_phase_is_an_error(tmp_path):
    with pytest.raises(SystemExit):
        run(tmp_path, '--only', 'sudo-make-me-a-robot')


def test_readback_verify_catches_mismatch(tmp_path, monkeypatch):
    # Sabotage open-for-read after write: verify must raise, not shrug.
    report = prov.Report()
    ctx = prov.Ctx(str(tmp_path), False, report)
    real_open = open

    state = {'written': False}

    def sneaky_open(path, mode='r', *a, **k):
        f = real_open(path, mode, *a, **k)
        if 'w' in mode:
            state['written'] = True
            return f
        if state['written'] and str(path).endswith('victim.txt'):
            class Lie:
                def read(self):
                    return 'not what was written'

                def __enter__(self):
                    return self

                def __exit__(self, *e):
                    f.close()
            return Lie()
        return f

    monkeypatch.setattr('builtins.open', sneaky_open)
    with pytest.raises(RuntimeError, match='read-back'):
        prov.write_verified(ctx, 'victim.txt', 'truth\n', 'test')
