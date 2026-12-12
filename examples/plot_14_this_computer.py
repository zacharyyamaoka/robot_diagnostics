"""
14 · This computer, as a part
=============================

``ComputerDiagnostics`` reads a robot_msgs ``Metrics`` carrying ``cpu_percent``, ``memory_percent``,
``disk_free_percent`` and ``cpu_temp_c``. This example samples the machine that builds these docs, with the standard
library only (``/proc/stat``, ``/proc/meminfo``, ``shutil.disk_usage``, ``/sys/class/hwmon``), 8 times 0.25 s apart,
and judges them with ROS 2 ``diagnostic_common_diagnostics``' own defaults (cpu and memory warn above 90 %, disk free warns
below 5 % and errors below 1 %). The numbers are this machine's, at build time.
"""

import glob
import shutil
import time

import matplotlib.pyplot as plt
from robot_msgs.std import Header, Metrics

from robot_diagnostics import ComputerDiagnostics, diagnose, initial_state, update


def cpu_times():
    """Per-core (busy, total) jiffies from /proc/stat."""
    cores = []
    with open("/proc/stat") as stat:
        for line in stat:
            if line.startswith("cpu") and line[3].isdigit():
                numbers = [int(x) for x in line.split()[1:]]
                idle = numbers[3] + numbers[4]
                cores.append((sum(numbers) - idle, sum(numbers)))
    return cores


def memory_percent():
    info = {}
    with open("/proc/meminfo") as meminfo:
        for line in meminfo:
            key, value = line.split(":")
            info[key] = int(value.split()[0])
    return 100.0 * (1 - info["MemAvailable"] / info["MemTotal"])


def cpu_temp_c():
    """The CPU's own sensor (hwmon k10temp / coretemp / cpu_thermal), else the hottest thermal zone."""
    temperatures = []
    for hwmon in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if open(f"{hwmon}/name").read().strip() in ("k10temp", "coretemp", "cpu_thermal"):
                temperatures += [int(open(path).read()) / 1000.0 for path in glob.glob(f"{hwmon}/temp*_input")]
        except (OSError, ValueError):
            pass
    if temperatures:
        return max(temperatures)
    for zone in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            temperatures.append(int(open(zone).read()) / 1000.0)
        except (OSError, ValueError):
            pass
    return max(temperatures) if temperatures else float("nan")  # NaN = not measured: the task stays not_run


def sample(previous):
    """One Metrics reading: the busiest core since `previous`, memory, disk free on /, the hottest thermal zone."""
    now_times = cpu_times()
    busiest = max(100.0 * (b1 - b0) / max(t1 - t0, 1) for (b0, t0), (b1, t1) in zip(previous, now_times))
    disk = shutil.disk_usage("/")
    values = {"cpu_percent": busiest, "memory_percent": memory_percent(),
              "disk_free_percent": 100.0 * disk.free / disk.total, "cpu_temp_c": cpu_temp_c()}
    return Metrics.from_mapping(values, header=Header(stamp=time.time()), path="host"), now_times


spec = ComputerDiagnostics()
dx_state, previous, history = initial_state(spec), cpu_times(), []
for _ in range(8):
    time.sleep(0.25)
    reading, previous = sample(previous)
    dx_state = update(spec, dx_state, reading, reading.header.stamp)
    history.append(reading.as_dict())

records = diagnose(spec, dx_state, time.time(), path="host")
for record in records:
    print(f"{record.level:7s} {record.path:16s} {record.code:34s} {record.message}")

limits = {"cpu_percent": 90.0, "memory_percent": 90.0, "disk_free_percent": 5.0}
colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
by_task = {record.path.rsplit(".", 1)[-1]: record for record in records[1:]}
figure, axes = plt.subplots(figsize=(8, 5))
names = ["cpu_percent", "memory_percent", "disk_free_percent"]
tasks = ["cpu", "memory", "disk_free"]
means = [sum(sample[name] for sample in history) / len(history) for name in names]
axes.bar(range(3), means, color=[colors[by_task[task].level] for task in tasks], width=0.6)
for x, name in enumerate(names):
    axes.hlines(limits[name], x - 0.4, x + 0.4, color="#c62828", ls="--")
    axes.text(x, means[x] + 2, f"{means[x]:.1f} %", ha="center", fontsize=13)
axes.set_xticks(range(3), ["cpu (busiest core)", "memory used", "disk free"])
axes.set(ylabel="%", ylim=(0, 105), title="ComputerDiagnostics on the docs build machine (dashes: ROS defaults)")
plt.show()
