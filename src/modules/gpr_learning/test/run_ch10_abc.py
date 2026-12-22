"""Build the C++ tests after make micoair_h743-v2_default. Optional input: baseline ULog."""
from pathlib import Path
import io
import sys
import subprocess
import tempfile

here = Path(__file__).resolve().parent
modules = here.parent
source = modules.parents[2]
build = source / 'build/micoair_h743-v2_default'
data = ''
if len(sys.argv) > 1:
    import numpy as np
    from pyulog import ULog

    log = ULog(sys.argv[1], ['sensor_gyro_fifo', 'gpr_phase_state'])
    assert not log.get_dataset('gpr_phase_state').data['apply_enabled'].any()
    f = next(row.data for row in log.data_list if row.name == 'sensor_gyro_fifo'
             and (row.data['device_id'] == 6684690).all())
    assert (f['samples'] == 1).all() and (f['dt'] == 1000).all()
    buf = io.StringIO()
    np.savetxt(buf, np.column_stack([f[k] for k in ('timestamp_sample','scale','x[0]','y[0]','z[0]')]),
               fmt=['%d','%.12g','%d','%d','%d'])
    data = buf.getvalue()

with tempfile.TemporaryDirectory(prefix='ch10_abc_') as temp:
    root = Path(temp)
    def put(name,txt):
        f=root/name
        f.parent.mkdir(exist_ok=True,parents=True)
        f.write_text(txt)
    put('uORB/uORB.h', '''#pragma once
#include <cstdint>
#define __EXPORT
#define ORB_DECLARE(x)
#define ORB_ID(x) 0
struct orb_metadata {};
''')
    put('uORB/Subscription.hpp','''#pragma once
#include <uORB/topics/gpr_phase_state.h>
extern gpr_phase_state_s state_msg;
namespace uORB {
struct Subscription {
    Subscription(int) {}
    bool update(gpr_phase_state_s *state) { *state=state_msg; return true; }
};
}
''')
    put('uORB/Publication.hpp','''#pragma once
#include <uORB/topics/gpr_gyro_raw.h>
extern gpr_gyro_raw_s raw_msg;
namespace uORB {
template<class T> struct Publication {
    Publication(int) {}
    bool publish(const T& msg) { raw_msg=msg; return true; }
};
}
''')
    put('drivers/drv_hrt.h','#pragma once\n#include <cstdint>\nextern uint64_t current_time;\ninline uint64_t hrt_absolute_time(){return current_time;}\n')
    put('px4_platform_common/log.h','#pragma once\n#define PX4_ERR(...) __builtin_trap()\n')

    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', root, '-I', modules, '-I', source/'src', '-I', build,
                    modules/'PhaseTracker.cpp', source/'src/lib/gpr_compensation/GprCompensator.cpp',
                    here/'ch10_abc.cpp', '-o', root/'ch10_abc'], check=True)
    subprocess.run([root/'ch10_abc'], input=data, text=True, check=True)
