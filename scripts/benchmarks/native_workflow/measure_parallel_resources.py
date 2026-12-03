"""Sample Linux process resources for a dedicated diagnostic run."""
import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time


@dataclass(frozen=True)
class Process:
    pid: int
    parent_pid: int
    group: int
    session: int
    start_ticks: int
    cpu_ticks: int
    rss_pages: int
    state: str

    @property
    def identity(self):
        return self.pid, self.start_ticks


def read_stat(directory):
    try:
        raw = (directory / 'stat').read_text(errors='replace')
        boundary = raw.rindex(')')
        fields = raw[boundary + 1:].split()
        return Process(
            pid=int(raw.split(' ', 1)[0]),
            parent_pid=int(fields[1]),
            group=int(fields[2]),
            session=int(fields[3]),
            start_ticks=int(fields[19]),
            cpu_ticks=int(fields[11]) + int(fields[12]),
            rss_pages=max(0, int(fields[21])),
            state=fields[0],
        )
    except (OSError, ValueError, IndexError):
        return None


def snapshot(proc_root):
    processes = {}
    for path in proc_root.iterdir():
        if path.name.isdecimal():
            process = read_stat(path)
            if process is not None:
                processes[process.pid] = process
    return processes


def descendants(processes, root_pid, seen):
    selected = {
        p.pid for p in processes.values()
        if p.session == root_pid or p.identity in seen
    }
    # A descendant can create its own session while it still has a tracked parent.
    while True:
        children = {p.pid for p in processes.values() if p.parent_pid in selected}
        if children <= selected:
            return [processes[pid] for pid in sorted(selected)]
        selected.update(children)


def read_counters(path, keys):
    try:
        result = {}
        for line in path.read_text().splitlines():
            key, _, value = line.partition(':')
            if key in keys:
                result[key] = int(value.split()[0])
        return result or None
    except (OSError, ValueError, IndexError):
        return None


def read_process_sample(proc_root, process, page_bytes):
    directory = proc_root / str(process.pid)
    pss = read_counters(directory / 'smaps_rollup', {'Pss'})
    io = read_counters(directory / 'io', {'rchar', 'wchar', 'read_bytes', 'write_bytes'})
    # Reject a sample if this directory switched to a different lifetime mid-read.
    latest = read_stat(directory)
    if latest is None or latest.identity != process.identity:
        return None
    pss_bytes = pss['Pss'] * 1024 if pss else None
    if latest.state == 'Z':
        pss_bytes = 0
    return {
        'pid': latest.pid,
        'start_ticks': latest.start_ticks,
        'state': latest.state,
        'cpu_ticks': latest.cpu_ticks,
        'rss_bytes': latest.rss_pages * page_bytes,
        'pss_bytes': pss_bytes,
        'io_bytes': io,
    }


def query_gpu(executable, tracked_pids, mps_pids):
    if executable is None:
        return {'status': 'nvidia_smi_unavailable', 'rows': [], 'observed_total_mib': None}
    try:
        result = subprocess.run(
            [executable, '--query-compute-apps=gpu_uuid,pid,used_gpu_memory',
             '--format=csv,noheader,nounits'],
            capture_output=True, text=True, timeout=2, check=True,
        )
    except (OSError, subprocess.SubprocessError) as error:
        return {
            'status': 'query_failed', 'error': str(error),
            'rows': [], 'observed_total_mib': None,
        }

    rows = []
    for line in result.stdout.splitlines():
        fields = [value.strip() for value in line.split(',')]
        if len(fields) != 3 or not fields[1].isdecimal():
            # Some driver versions print a message instead of an empty listing.
            if line.strip() and line.strip().lower() != 'no running processes found':
                return {
                    'status': 'unexpected_output', 'error': line,
                    'rows': rows, 'observed_total_mib': None,
                }
            continue
        gpu_uuid, raw_pid, memory = fields
        pid = int(raw_pid)
        if pid in tracked_pids or pid in mps_pids:
            rows.append({
                'gpu_uuid': gpu_uuid,
                'pid': pid,
                'mps_server': pid in mps_pids,
                'used_memory_mib': int(memory) if memory.isdecimal() else None,
            })
    values = [row['used_memory_mib'] for row in rows]
    return {
        'status': 'ok',
        'rows': rows,
        'observed_total_mib': sum(values) if values and None not in values else None,
    }


def take_sample(proc_root, root_pid, seen, page_bytes, ticks_per_second,
                executable, mps_pids, started):
    sample = {'elapsed_seconds': time.monotonic() - started}
    processes = descendants(snapshot(proc_root), root_pid, seen)
    rows = []
    for process in processes:
        seen[process.identity] = max(seen.get(process.identity, 0), process.cpu_ticks)
        row = read_process_sample(proc_root, process, page_bytes)
        if row is not None:
            seen[process.identity] = max(seen[process.identity], row['cpu_ticks'])
            rows.append(row)
    pss_subset = [row['pss_bytes'] for row in rows if row['pss_bytes'] is not None]
    sample.update(
        processes=rows,
        missing_process_samples=len(processes) - len(rows),
        rss_bytes=sum(row['rss_bytes'] for row in rows),
        pss_available_processes=len(pss_subset),
        pss_bytes=sum(pss_subset) if rows and len(pss_subset) == len(processes) else None,
        cpu_seconds_observed=sum(seen.values()) / ticks_per_second,
        gpu=query_gpu(executable, {row['pid'] for row in rows}, mps_pids),
    )
    sample['collection_seconds'] = time.monotonic() - started - sample['elapsed_seconds']
    return sample


def group_is_active(group):
    return any(
        process.group == group and process.session == group and process.state != 'Z'
        for process in snapshot(Path('/proc')).values()
    )


def cleanup_group(child):
    # Keep the leader unreaped until after signaling so the group ID cannot be reused.
    try:
        os.killpg(child.pid, signal.SIGTERM)
    except ProcessLookupError:
        return child.wait()
    try:
        deadline = time.monotonic() + 0.5
        while group_is_active(child.pid):
            if time.monotonic() >= deadline:
                break
            time.sleep(0.025)
        else:
            return child.wait()
    except OSError:
        # If /proc becomes unreadable, still clean up the owned group.
        pass
    try:
        os.killpg(child.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    return child.wait()


def maximum(values):
    return max((value for value in values if value is not None), default=None)


def run(command, interval, mps_pids, gpu_executable):
    page_bytes = os.sysconf('SC_PAGE_SIZE')
    ticks = os.sysconf('SC_CLK_TCK')
    samples, seen = [], {}
    interrupted = None
    child = None
    status = 'monitor_error'
    error = None
    returncode = None

    def on_signal(signum, _frame):
        nonlocal interrupted
        interrupted = signum

    original_handlers = {
        signum: signal.signal(signum, on_signal)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    started = time.monotonic()
    try:
        child = subprocess.Popen(command, start_new_session=True)
        next_sample = started
        while interrupted is None and os.waitid(
            os.P_PID, child.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT,
        ) is None:
            now = time.monotonic()
            if now >= next_sample:
                samples.append(take_sample(
                    Path('/proc'), child.pid, seen, page_bytes, ticks,
                    gpu_executable, mps_pids, started,
                ))
                now = time.monotonic()
                next_sample += interval
                if next_sample <= now:
                    next_sample = now + interval
            else:
                time.sleep(min(next_sample - now, 0.05))
        status = 'exited'
    except Exception as exc:
        status = 'spawn_failed' if child is None else 'monitor_error'
        error = str(exc)
    finally:
        duration = time.monotonic() - started
        try:
            if child is not None:
                root = read_stat(Path('/proc') / str(child.pid))
                if root is not None:
                    seen[root.identity] = max(seen.get(root.identity, 0), root.cpu_ticks)
                returncode = cleanup_group(child)
        finally:
            for signum, handler in original_handlers.items():
                signal.signal(signum, handler)

    if interrupted is not None:
        status = 'interrupted'
    elif status == 'exited':
        status = 'completed' if returncode == 0 else 'command_failed'
    return {
        'purpose': 'resource_diagnostic_only',
        'command': command,
        'status': status,
        'error': error,
        'interrupted_signal': interrupted,
        'command_returncode': returncode,
        'observed_duration_seconds': duration,
        'requested_interval_seconds': interval,
        'gpu_query_enabled': gpu_executable is not None,
        'mps_server_pids': sorted(mps_pids),
        'clock_ticks_per_second': ticks,
        'page_bytes': page_bytes,
        'summary': {
            'sampled_peak_rss_bytes': maximum(s['rss_bytes'] for s in samples),
            'sampled_peak_complete_pss_bytes': maximum(s['pss_bytes'] for s in samples),
            'sampled_peak_gpu_memory_mib': maximum(
                s['gpu']['observed_total_mib'] for s in samples
            ),
            'cpu_seconds_observed': sum(seen.values()) / ticks,
            'process_lifetimes_observed': len(seen),
        },
        'samples': samples,
    }


def publish_json(path, report):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', dir=path.parent, delete=False,
    ) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(report, stream, indent=2)
            stream.write('\n')
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--command-json', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--interval', type=float, default=0.2)
    parser.add_argument('--mps-server-pid', type=int, action='append', default=[])
    parser.add_argument('--no-gpu', action='store_true', help='Skip nvidia-smi polling.')
    args = parser.parse_args()
    if not sys.platform.startswith('linux') or not Path('/proc/self/stat').is_file():
        parser.error('Linux with /proc mounted is required')
    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error('--interval must be finite and positive')
    if any(pid <= 0 for pid in args.mps_server_pid):
        parser.error('--mps-server-pid must be positive')
    if args.command_json.resolve() == args.out.resolve():
        parser.error('--command-json and --out must be different files')
    try:
        command = json.loads(args.command_json.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if (not isinstance(command, list) or not command
            or not all(isinstance(arg, str) and '\0' not in arg for arg in command)
            or not command[0]):
        parser.error('--command-json must contain a nonempty argv array of strings')
    gpu_executable = None if args.no_gpu else shutil.which('nvidia-smi')
    report = run(command, args.interval, set(args.mps_server_pid), gpu_executable)
    publish_json(args.out, report)
    if report['interrupted_signal'] is not None:
        return 128 + report['interrupted_signal']
    if report['status'] in {'spawn_failed', 'monitor_error'}:
        return 1
    code = report['command_returncode']
    return code if code >= 0 else 128 - code


if __name__ == '__main__':
    sys.exit(main())
