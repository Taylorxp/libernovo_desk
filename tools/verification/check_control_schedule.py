"""Exercise actual Control release/quota state without a scheduler or SDK."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMP = ROOT / "components"
TASK = COMP / "application/tasks/src/control_task"
H = r"""
#include <assert.h>
#include "app_control_schedule.h"
int main(void){
    app_control_schedule_t s;
    app_control_schedule_init(&s,UINT32_MAX-4U,10);
    assert(!app_control_schedule_wait(&s,UINT32_MAX-4U));
    app_control_schedule_cycle(&s,UINT32_MAX-4U,1000);
    assert(s.next_ms==5 && s.quota==4 && s.stats.cycles==1);
    assert(app_control_schedule_wait(&s,0)==5);
    for(unsigned i=0;i<4;i++)app_control_schedule_consume(&s);
    assert(!s.quota && s.stats.quota_hits==1);
    app_control_schedule_consume(&s); assert(s.stats.quota_hits==1);
    assert(!app_control_schedule_wait(&s,5));
    app_control_schedule_cycle(&s,5,1000);
    assert(s.next_ms==15 && s.quota==4 && s.stats.max_gap_ms==10);
    app_control_schedule_cycle(&s,39,12000);
    assert(s.next_ms==55 && s.stats.missed_releases==3);
    assert(s.stats.max_lateness_ms==24 && s.stats.max_gap_ms==34);
    assert(s.stats.overruns==1 && s.stats.max_step_us==12000);
    assert(app_control_schedule_wait(&s,51)==4);
    return 0;
}
"""
cc = shutil.which("gcc") or shutil.which("clang")
assert cc
with tempfile.TemporaryDirectory(prefix="od2-control-schedule-") as td:
    t = Path(td)
    (t / "h.c").write_text(H, encoding="utf8")
    includes = [f"-I{p}" for p in COMP.rglob("include")] + [f"-I{TASK}"]
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *includes, str(t/"h.c"), str(TASK/"app_control_schedule.c"), "-o", str(t/"h.exe")], check=True, timeout=40)
    subprocess.run([str(t/"h.exe")], check=True, timeout=10)
print("PASS: real Control absolute release, wrap, skip, bounded ordinary quota and timing counters.")
